//! The NCP's NV journals, each bound to its [`crate::layout`] window, and
//! the opening policy (the EFR32MG24 NCP's, on 4 KiB pages).
//!
//! Opening policy (before the stack reads anything):
//!
//! * any 4 KiB page start of the NV region that holds neither erased flash
//!   nor one of our record magics (another firmware's settings, a previous
//!   application image that reached this far, a bootloader that used the
//!   space): every window is erased, even if records of ours survive in
//!   pages the other user never touched ([`Opened::Foreign`]);
//! * no valid security record (blank flash, or foreign bytes that happen to
//!   leave every page start alone): every window is erased — foreign bytes
//!   are never interpreted ([`Opened::Fresh`]);
//! * a valid security record of another role image (e.g. a zigbee-rs
//!   router whose journal overlapped this window): `select_role_tag`
//!   clears its keys while keeping the outgoing frame-counter limits, and
//!   the other journals are erased ([`Opened::RoleChanged`]);
//! * a valid NCP journal is preserved ([`Opened::Existing`]).
//!
//! A power loss during an erase repeats the same path on the next boot.

use embedded_storage::nor_flash::NorFlash;
use zigbee_runtime::security_journal::SecurityStateJournal;
use zigbee_runtime::security_store::{SecurityStateStore, SecurityStoreError};

use crate::layout::{APS_TABLES, CHILDREN, GREEN_POWER, NV_SIZE, NV_START, PAGE_SIZE, SECURITY};
#[cfg(test)]
use crate::layout::{IDENTITY, TRUST_CENTER};

/// How the journals were found.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Opened {
    /// A valid NCP journal set.
    Existing,
    /// Blank NV, or no valid security record: every window erased.
    Fresh,
    /// A page start held foreign data: every window erased, whatever
    /// records of ours it still held.
    Foreign(ForeignPage),
    /// Another role's journal: keys cleared (counter limits kept), the
    /// other journals erased.
    RoleChanged,
}

/// The first page start of the NV region that is not ours (boot log).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ForeignPage {
    /// Bus address of the page.
    pub address: u32,
    /// Its first word (little-endian).
    pub first_word: u32,
}

/// The opening policy over any flash: `security` is the security window,
/// `nv` mints a view of the whole NV region (offset 0 = [`NV_START`]).
/// (Host builds use it in the tests only.)
#[cfg_attr(not(target_os = "none"), allow(dead_code))]
fn prepare<Sec, Nv, const SECTOR: usize>(
    security: &mut SecurityStateJournal<Sec, SECTOR>,
    mut nv: impl FnMut() -> Nv,
    role_tag: u16,
) -> Result<Opened, SecurityStoreError>
where
    Sec: NorFlash,
    Nv: NorFlash,
{
    let mut opened = Opened::Existing;
    let foreign = foreign_page(&mut nv())?;
    if foreign.is_some() || security.load()?.is_none() {
        nv().erase(0, NV_SIZE as u32)
            .map_err(|_| SecurityStoreError::Hardware)?;
        // Re-read the erased journal.
        let _ = security.storage_mut();
        opened = foreign.map_or(Opened::Fresh, Opened::Foreign);
    }
    if security.select_role_tag(role_tag)? {
        // Everything but the identity and security windows.
        nv().erase(APS_TABLES.start - NV_START, SECURITY.start - NV_START)
            .map_err(|_| SecurityStoreError::Hardware)?;
        opened = Opened::RoleChanged;
    }
    Ok(opened)
}

/// Record magics of every journal in the NV region (word 0 of a slot).
/// Every 4 KiB page start is a slot start: every logical sector is a whole
/// number of pages and every slot size divides the page (security 128 B,
/// Trust Center 4 KiB, children 1 KiB, GP 1 KiB with 32 B counter records,
/// APS 2 KiB, settings 64 B).
#[cfg_attr(not(target_os = "none"), allow(dead_code))]
const OUR_MAGICS: [[u8; 4]; 10] = [
    *b"ZBSS", // security record
    *b"ZBSR", // security replay snapshot
    *b"ZBTS", // Trust Center stream chunk
    *b"ZBTC", // Trust Center record (pre-stream layout)
    *b"ZBCT", // child table
    *b"ZBGP", // GP proxy table
    *b"ZBGC", // GP frame counters
    *b"ZBGS", // GP sink table
    *b"ZBAT", // APS tables
    *b"ZBST", // settings / identity
];

/// Whether `word` can start a page of ours: erased flash, or one of
/// [`OUR_MAGICS`] programmed completely or partly (an interrupted program
/// only leaves some of the magic's 0 bits at 1).
#[cfg_attr(not(target_os = "none"), allow(dead_code))]
const fn ours(word: u32) -> bool {
    if word == u32::MAX {
        return true;
    }
    let mut i = 0;
    while i < OUR_MAGICS.len() {
        let magic = u32::from_le_bytes(OUR_MAGICS[i]);
        if word & magic == magic {
            return true;
        }
        i += 1;
    }
    false
}

/// The first page of the NV region whose first word is not [`ours`].
#[cfg_attr(not(target_os = "none"), allow(dead_code))]
fn foreign_page<Nv: NorFlash>(nv: &mut Nv) -> Result<Option<ForeignPage>, SecurityStoreError> {
    let mut page = 0;
    while page < NV_SIZE {
        let mut word = [0u8; 4];
        nv.read(page as u32, &mut word)
            .map_err(|_| SecurityStoreError::Hardware)?;
        let word = u32::from_le_bytes(word);
        if !ours(word) {
            return Ok(Some(ForeignPage {
                address: NV_START + page as u32,
                first_word: word,
            }));
        }
        page += PAGE_SIZE;
    }
    Ok(None)
}

// Every page start of the region is a slot start (see `OUR_MAGICS`).
const _: () = {
    use zigbee_runtime::{aps_table_store, child_store, gp_store, security_journal};
    assert!(PAGE_SIZE.is_multiple_of(security_journal::SECURITY_JOURNAL_SLOT_SIZE));
    assert!(PAGE_SIZE.is_multiple_of(child_store::CHILD_JOURNAL_SLOT_SIZE));
    assert!(PAGE_SIZE.is_multiple_of(gp_store::GP_PROXY_JOURNAL_SLOT_SIZE));
    assert!(PAGE_SIZE.is_multiple_of(gp_store::GP_COUNTER_RECORD_SIZE));
    assert!(PAGE_SIZE.is_multiple_of(aps_table_store::APS_TABLE_JOURNAL_SLOT_SIZE));
    assert!(PAGE_SIZE.is_multiple_of(zigbee_runtime::settings_journal::SETTINGS_SLOT_SIZE));
    assert!(
        PAGE_SIZE
            .is_multiple_of(zigbee_runtime::trust_center_stream::TRUST_CENTER_STREAM_SLOT_SIZE)
    );
    // The role-change erase range is contiguous: APS, GP, children, TC.
    assert!(APS_TABLES.end() == GREEN_POWER.start);
    assert!(GREEN_POWER.end() == CHILDREN.start);
    assert!(CHILDREN.end() == crate::layout::TRUST_CENTER.start);
    assert!(crate::layout::TRUST_CENTER.end() == SECURITY.start);
    assert!(crate::layout::IDENTITY.end() == APS_TABLES.start);
};

#[cfg(target_os = "none")]
pub use target::*;

#[cfg(target_os = "none")]
mod target {
    use super::*;
    use crate::flash::{Flash, NvWindow};
    use crate::layout::{IDENTITY, TRUST_CENTER};
    use core::mem::MaybeUninit;
    use zigbee_runtime::aps_table_store::ApsTableJournal;
    use zigbee_runtime::child_store::ChildTableJournal;
    use zigbee_runtime::gp_store::GpProxyJournal;
    use zigbee_runtime::settings_journal::SettingsJournal;
    use zigbee_runtime::trust_center_stream::{
        TRUST_CENTER_STREAM_MIN_SECTOR_SIZE, TrustCenterStreamJournal,
    };

    pub type SecurityFlash = NvWindow<{ SECURITY.start }, { SECURITY.size }>;
    pub type TrustCenterFlash = NvWindow<{ TRUST_CENTER.start }, { TRUST_CENTER.size }>;
    pub type ChildFlash = NvWindow<{ CHILDREN.start }, { CHILDREN.size }>;
    pub type GreenPowerFlash = NvWindow<{ GREEN_POWER.start }, { GREEN_POWER.size }>;
    pub type ApsTableFlash = NvWindow<{ APS_TABLES.start }, { APS_TABLES.size }>;
    pub type IdentityFlash = NvWindow<{ IDENTITY.start }, { IDENTITY.size }>;
    type NvFlash = NvWindow<NV_START, NV_SIZE>;

    /// NWK/APS reservations, keys and replay floors: 2 x 16 KiB.
    pub type SecurityStore = SecurityStateJournal<SecurityFlash, { SECURITY.sector }>;
    /// Trust Center devices (256), streamed across 4 KiB chunk slots of
    /// 2 x 32 KiB logical sectors.
    pub type TrustCenterStore = TrustCenterStreamJournal<TrustCenterFlash, { TRUST_CENTER.sector }>;
    /// 64 children in 1 KiB slots (`ncp-capacity`).
    pub type ChildStore = ChildTableJournal<ChildFlash, { CHILDREN.sector }>;
    /// GP combo journal (Proxy Table 8 + Sink Table 16).
    pub type GreenPowerStore = GpProxyJournal<GreenPowerFlash, { GREEN_POWER.sector }>;
    pub type ApsTableStore = ApsTableJournal<ApsTableFlash, { APS_TABLES.sector }>;
    /// IEEE override and persisted settings (reserved; not used yet).
    pub type IdentityStore = SettingsJournal<IdentityFlash, { IDENTITY.sector }>;

    const _: () = assert!(SecurityStore::NCP_SECTOR_FITS);
    const _: () = assert!(TRUST_CENTER_STREAM_MIN_SECTOR_SIZE <= TRUST_CENTER.sector);

    /// The journals other than the security journal, available once
    /// [`open`] has applied the opening policy. Consuming the token is the
    /// only way to construct them, so each window has exactly one journal.
    pub struct Journals {
        _owned: (),
    }

    /// The journals a [`Journals`] token opens.
    pub struct JournalSet {
        pub trust_center: TrustCenterStore,
        pub children: ChildStore,
        pub green_power: GreenPowerStore,
        pub aps_tables: ApsTableStore,
    }

    impl Journals {
        /// Open the remaining journals (each over its own window). Not
        /// inlined: the journals are built in this frame, a sibling of the
        /// caller's other boot steps.
        #[inline(never)]
        pub fn open(self) -> JournalSet {
            // SAFETY: the windows are disjoint from each other, from the
            // security window, from the application and from the kept
            // bootloader regions (layout.rs and the linker script assert
            // it); `open` consumed the only flash handle and created one
            // token.
            unsafe {
                JournalSet {
                    trust_center: TrustCenterStore::new(
                        TrustCenterFlash::new_unchecked(),
                        0,
                        TRUST_CENTER.sector as u32,
                    ),
                    children: ChildStore::new_with_sector_size(
                        ChildFlash::new_unchecked(),
                        0,
                        CHILDREN.sector as u32,
                    ),
                    green_power: GreenPowerStore::new(
                        GreenPowerFlash::new_unchecked(),
                        0,
                        GREEN_POWER.sector as u32,
                    ),
                    aps_tables: ApsTableStore::new_with_sector_size(
                        ApsTableFlash::new_unchecked(),
                        0,
                        APS_TABLES.sector as u32,
                    ),
                }
            }
        }
    }

    /// Apply the opening policy from the exclusive flash handle: open the
    /// security journal directly in `security` (static storage of the
    /// composition root, so the journal never crosses the stack) and
    /// return the token for the other journals.
    #[inline(never)]
    pub fn open(
        flash: Flash,
        role_tag: u16,
        security: &mut MaybeUninit<SecurityStore>,
    ) -> Result<(&mut SecurityStore, Journals, Opened), SecurityStoreError> {
        let _owned = flash;
        // SAFETY: see `Journals::open`; every `NvFlash` minted by the
        // closure is a temporary dropped before the journals are used.
        let security = security.write(SecurityStore::new_with_sector_size(
            unsafe { SecurityFlash::new_unchecked() },
            0,
            SECURITY.sector as u32,
        ));
        let opened = prepare(security, || unsafe { NvFlash::new_unchecked() }, role_tag)?;
        Ok((security, Journals { _owned: () }, opened))
    }
}

#[cfg(test)]
mod tests {
    //! The opening policy on a RAM model of the NV region (nRF52840 NVMC
    //! rules: 4-byte programs that only clear bits, 4 KiB page erases).

    use super::*;
    use core::cell::RefCell;
    use embedded_storage::nor_flash::{ErrorType, NorFlashErrorKind, ReadNorFlash};
    use std::rc::Rc;
    use std::vec;
    use std::vec::Vec;
    use zigbee_runtime::security_store::{PersistentSecurityState, SecurityStateStore};

    use crate::layout::NV_END;

    const PAGE: usize = PAGE_SIZE;

    fn marked(magic: &[u8; 4], fill: u8) -> [u8; 16] {
        let mut record = [fill; 16];
        record[..4].copy_from_slice(magic);
        record
    }

    fn lcg(seed: &mut u32) -> u32 {
        *seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        *seed
    }

    struct View {
        nv: Rc<RefCell<Vec<u8>>>,
        base: usize,
        size: usize,
    }

    impl View {
        fn range(
            &self,
            offset: u32,
            len: usize,
        ) -> Result<core::ops::Range<usize>, NorFlashErrorKind> {
            let start = offset as usize;
            let end = start
                .checked_add(len)
                .ok_or(NorFlashErrorKind::OutOfBounds)?;
            if end > self.size {
                return Err(NorFlashErrorKind::OutOfBounds);
            }
            Ok(self.base + start..self.base + end)
        }
    }

    impl ErrorType for View {
        type Error = NorFlashErrorKind;
    }

    impl ReadNorFlash for View {
        const READ_SIZE: usize = 1;
        fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), Self::Error> {
            let range = self.range(offset, bytes.len())?;
            bytes.copy_from_slice(&self.nv.borrow()[range]);
            Ok(())
        }
        fn capacity(&self) -> usize {
            self.size
        }
    }

    impl NorFlash for View {
        const WRITE_SIZE: usize = 4;
        const ERASE_SIZE: usize = PAGE;
        fn erase(&mut self, from: u32, to: u32) -> Result<(), Self::Error> {
            if !(from as usize).is_multiple_of(PAGE)
                || !(to as usize).is_multiple_of(PAGE)
                || from >= to
            {
                return Err(NorFlashErrorKind::NotAligned);
            }
            let range = self.range(from, (to - from) as usize)?;
            self.nv.borrow_mut()[range].fill(0xFF);
            Ok(())
        }
        fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), Self::Error> {
            if !(offset as usize).is_multiple_of(4) || !bytes.len().is_multiple_of(4) {
                return Err(NorFlashErrorKind::NotAligned);
            }
            let range = self.range(offset, bytes.len())?;
            for (cell, byte) in self.nv.borrow_mut()[range].iter_mut().zip(bytes) {
                if *cell & *byte != *byte {
                    return Err(NorFlashErrorKind::Other);
                }
                *cell &= *byte;
            }
            Ok(())
        }
    }

    type SecurityStore<F> = SecurityStateJournal<F, { SECURITY.sector }>;

    struct Region(Rc<RefCell<Vec<u8>>>);

    impl Region {
        fn filled(byte: u8) -> Self {
            Self(Rc::new(RefCell::new(vec![byte; NV_SIZE])))
        }
        fn nv(&self) -> View {
            View {
                nv: self.0.clone(),
                base: 0,
                size: NV_SIZE,
            }
        }
        fn journal(&self) -> SecurityStore<View> {
            SecurityStateJournal::new_with_sector_size(
                View {
                    nv: self.0.clone(),
                    base: (SECURITY.start - NV_START) as usize,
                    size: SECURITY.size,
                },
                0,
                SECURITY.sector as u32,
            )
        }
        fn open(&self, role_tag: u16) -> (SecurityStore<View>, Opened) {
            let mut journal = self.journal();
            let opened = prepare(&mut journal, || self.nv(), role_tag).unwrap();
            (journal, opened)
        }
        fn bytes(&self, start: u32, end: u32) -> Vec<u8> {
            self.0.borrow()[(start - NV_START) as usize..(end - NV_START) as usize].to_vec()
        }
        fn fill(&self, start: u32, data: &[u8]) {
            let at = (start - NV_START) as usize;
            self.0.borrow_mut()[at..at + data.len()].copy_from_slice(data);
        }
    }

    fn assert_erased(region: &Region) {
        assert!(region.bytes(NV_START, NV_END).iter().all(|b| *b == 0xFF));
    }

    fn commissioned() -> PersistentSecurityState {
        let mut state = PersistentSecurityState::empty();
        state.commissioned = true;
        state.extended_pan_id = [0xE2; 8];
        state.pan_id = 0x4D2E;
        state.ieee_address = [0x0C, 0x0B, 0x0A, 0xFE, 0xFF, 0xE8, 0xE8, 0xB0];
        state.channel = 25;
        state.short_address = 0x0000;
        state.depth = 0;
        state.parent_address = 0xFFFF;
        state.network_key = [0x5A; 16];
        state.global_counter_limit = 0x0001_2000;
        state
    }

    #[test]
    fn blank_flash_opens_fresh_and_keeps_a_first_record() {
        let region = Region::filled(0xFF);
        let (mut journal, opened) = region.open(crate::ROLE_TAG);
        assert_eq!(opened, Opened::Fresh);
        journal.store(&commissioned()).unwrap();
        let (mut journal, opened) = region.open(crate::ROLE_TAG);
        assert_eq!(opened, Opened::Existing);
        assert_eq!(journal.load(), Ok(Some(commissioned())));
    }

    #[test]
    fn arbitrary_bytes_and_torn_lookalikes_are_never_interpreted() {
        let region = Region::filled(0);
        let mut seed = 0xDEAD_BEEFu32;
        let mut bytes = vec![0u8; NV_SIZE];
        for byte in &mut bytes {
            *byte = (lcg(&mut seed) >> 24) as u8;
        }
        region.fill(NV_START, &bytes);
        let (_, opened) = region.open(crate::ROLE_TAG);
        assert!(matches!(opened, Opened::Foreign(_)));
        assert_erased(&region);
        // Every page start made to look like ours: the lookalike security
        // records fail their commit/CRC checks, nothing is interpreted.
        region.fill(NV_START, &bytes);
        let mut page = NV_START;
        while page < NV_END {
            region.fill(page, b"ZBSS");
            page += PAGE as u32;
        }
        assert_eq!(region.open(crate::ROLE_TAG).1, Opened::Fresh);
        assert_erased(&region);
        // All-zero flash is foreign too.
        let region = Region::filled(0);
        assert_eq!(
            region.open(crate::ROLE_TAG).1,
            Opened::Foreign(ForeignPage {
                address: NV_START,
                first_word: 0,
            })
        );
        assert_erased(&region);
    }

    #[test]
    fn our_journal_survives_and_other_windows_are_untouched() {
        let region = Region::filled(0xFF);
        let (mut journal, _) = region.open(crate::ROLE_TAG);
        journal.store(&commissioned()).unwrap();
        let record = marked(b"ZBTS", 0xA5);
        region.fill(TRUST_CENTER.start, &record);
        let (mut journal, opened) = region.open(crate::ROLE_TAG);
        assert_eq!(opened, Opened::Existing);
        assert_eq!(journal.load(), Ok(Some(commissioned())));
        assert_eq!(
            region.bytes(TRUST_CENTER.start, TRUST_CENTER.start + 16),
            record
        );
    }

    #[test]
    fn another_role_keeps_counters_and_erases_its_tables() {
        let region = Region::filled(0xFF);
        let (mut journal, _) = region.open(0x5401);
        journal.store(&commissioned()).unwrap();
        region.fill(APS_TABLES.start, &marked(b"ZBAT", 0xA5));
        region.fill(IDENTITY.start, &marked(b"ZBST", 0x5A));
        let (mut journal, opened) = region.open(crate::ROLE_TAG);
        assert_eq!(opened, Opened::RoleChanged);
        let state = journal.load().unwrap().unwrap();
        assert!(!state.commissioned);
        assert_eq!(
            state.global_counter_limit,
            commissioned().global_counter_limit
        );
        assert!(
            region
                .bytes(APS_TABLES.start, SECURITY.start)
                .iter()
                .all(|b| *b == 0xFF)
        );
        assert_eq!(
            region.bytes(IDENTITY.start, IDENTITY.start + 16),
            marked(b"ZBST", 0x5A)
        );
    }

    #[test]
    fn foreign_data_at_any_page_start_erases_the_region() {
        let words = [0xB29A_0001u32, 0, 0x1234_5678, 0xFFFF_0000, 0x2000_CD80];
        let mut page = NV_START;
        let mut n = 0;
        while page < NV_END {
            let word = words[n % words.len()];
            let region = Region::filled(0xFF);
            let (mut journal, _) = region.open(crate::ROLE_TAG);
            journal.store(&commissioned()).unwrap();
            region.fill(page, &word.to_le_bytes());
            let (mut journal, opened) = region.open(crate::ROLE_TAG);
            assert_eq!(
                opened,
                Opened::Foreign(ForeignPage {
                    address: page,
                    first_word: word,
                }),
                "{page:#x}"
            );
            assert_erased(&region);
            assert_eq!(journal.load(), Ok(None));
            page += PAGE as u32;
            n += 1;
        }
    }

    #[test]
    fn page_start_ownership_is_exact() {
        assert!(ours(u32::MAX));
        for magic in OUR_MAGICS {
            let magic = u32::from_le_bytes(magic);
            assert!(ours(magic));
            assert!(ours(magic | 0x8080_8080));
            assert!(!ours(magic & !(1 << magic.trailing_zeros())));
        }
        for word in [0xB29A_0001, 0, 0x1234_5678, 0x2000_CD80] {
            assert!(!ours(word), "{word:#010x}");
        }
        let mut seed = 0xC0FF_EE11;
        let passing = (0..16_384).filter(|_| ours(lcg(&mut seed))).count();
        assert!(passing < 40, "{passing}");
    }

    /// Our own journals after long use never look foreign: the security
    /// journal rolled over both sectors and every other window's slots
    /// stamped with its magics.
    #[test]
    fn our_page_starts_are_never_foreign() {
        let region = Region::filled(0xFF);
        let (mut journal, _) = region.open(crate::ROLE_TAG);
        let mut state = commissioned();
        let used = |region: &Region, start: u32| region.bytes(start, start + 4) == *b"ZBSS";
        let both_sectors = |region: &Region| {
            used(region, SECURITY.start)
                && used(region, SECURITY.start + PAGE as u32)
                && used(
                    region,
                    SECURITY.start + SECURITY.sector as u32 + PAGE as u32,
                )
        };
        for _ in 0..4 * SecurityStore::<View>::SLOTS_PER_SECTOR {
            if both_sectors(&region) {
                break;
            }
            state.global_counter_limit += 0x400;
            journal.store(&state).unwrap();
        }
        assert!(both_sectors(&region), "the journal rolled over");
        let mut seed = 0x5EED_0001;
        let windows: [(crate::layout::Window, usize, &[&[u8; 4]]); 5] = [
            (IDENTITY, 64, &[b"ZBST"]),
            (APS_TABLES, 2048, &[b"ZBAT"]),
            (GREEN_POWER, 1024, &[b"ZBGP", b"ZBGS", b"ZBGC"]),
            (CHILDREN, 1024, &[b"ZBCT"]),
            (TRUST_CENTER, 4096, &[b"ZBTS", b"ZBTC"]),
        ];
        for (window, slot, magics) in windows {
            let mut at = window.start;
            let mut n = 0;
            while at < window.end() {
                let mut record = vec![0u8; slot];
                record
                    .iter_mut()
                    .for_each(|b| *b = (lcg(&mut seed) >> 24) as u8);
                record[..4].copy_from_slice(magics[n % magics.len()]);
                region.fill(at, &record);
                at += slot as u32;
                n += 1;
            }
        }
        let torn = u32::from_le_bytes(*b"ZBCT") | 0x8000_0080;
        region.fill(CHILDREN.start + PAGE as u32, &torn.to_le_bytes());
        region.fill(APS_TABLES.start + PAGE as u32, &vec![0xFF; PAGE]);
        let before = region.bytes(NV_START, NV_END);
        let (mut journal, opened) = region.open(crate::ROLE_TAG);
        assert_eq!(opened, Opened::Existing);
        assert_eq!(journal.load(), Ok(Some(state)));
        assert_eq!(region.bytes(NV_START, NV_END), before, "nothing erased");
    }
}

//! The NCP's session cookie for this boot (spec 5.5: a new random non-zero
//! cookie at every boot).
//!
//! A host identifies the NCP instance by its cookie: a reboot that keeps
//! the cookie looks like a resynchronisation of the same instance, whose
//! network, endpoints and keys are still in place, and a host that
//! believes it replays nothing (zigbee-rs-hub saw exactly that on an
//! EFR32MG24 NCP whose cookie came from the EUI-64 and the start-up
//! timing, the same on every boot).
//!
//! An NCP whose chip has a proven hardware RNG draws the cookie from it.
//! One without ([`draw`]) keeps a boot counter in its identity window and
//! mixes it with whatever entropy it has: consecutive boots never repeat a
//! cookie, and boots of the same counter value (the window erased) differ
//! by their entropy.
//!
//! The counter lives in the identity record (format 1, as the ESP32 NCP's
//! `identity.rs`): `format`, `flags`, the 8-byte IEEE override, then
//! further settings as items `tag, len, value`, kept verbatim by a writer
//! that does not know them. This module owns the item [`TAG_BOOT`]
//! (`u32 boots, u32 last cookie`, little-endian) and leaves the rest of the
//! record as it finds it. A record of another format is neither read nor
//! overwritten (written by a newer image): the cookie then rests on the
//! entropy alone.

use zigbee_runtime::settings_journal::{MAX_SETTINGS_PAYLOAD, SettingsRecord, SettingsStore};

/// Identity record format this module reads and writes.
pub const FORMAT: u8 = 1;
/// Length of the format-1 fixed fields (format, flags, IEEE override).
const FIXED_LEN: usize = 10;
/// The boot item's tag.
pub const TAG_BOOT: u8 = 0xB0;
const BOOT_LEN: usize = 8;

/// This boot's cookie and the boot counter it came from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BootCookie {
    /// The session cookie: non-zero, never the previous boot's.
    pub cookie: u32,
    /// Boots counted in the identity window, this one included (0 when
    /// the window could not be used).
    pub boots: u32,
    /// The record could not be written (flash failure, a record of an
    /// unknown format): the next boot may not see this one.
    pub unrecorded: bool,
}

/// This boot's cookie from `entropy` (whatever the chip has: start-up
/// timing, its unique ID) and the boot counter in `store`, which is
/// advanced before the cookie is returned.
pub fn draw(store: &mut impl SettingsStore, entropy: u32) -> BootCookie {
    let loaded = store.load();
    let mut payload = [0xFFu8; MAX_SETTINGS_PAYLOAD];
    let (len, boots, last) = match &loaded {
        Ok(None) => {
            payload[0] = FORMAT;
            payload[1] = 0;
            (FIXED_LEN, 0, 0)
        }
        Ok(Some(record)) => {
            let bytes = record.as_slice();
            if bytes.first() != Some(&FORMAT) || bytes.len() < FIXED_LEN {
                return unrecorded(entropy);
            }
            payload[..bytes.len()].copy_from_slice(bytes);
            let (boots, last) = boot_item(&bytes[FIXED_LEN..]).unwrap_or((0, 0));
            (bytes.len(), boots, last)
        }
        Err(_) => return unrecorded(entropy),
    };
    let boots = boots.wrapping_add(1);
    let mut cookie = mix(entropy, boots);
    while cookie == 0 || cookie == last {
        cookie = mix(cookie, boots ^ 0x5A5A_5A5A);
    }
    let Some(len) = put_boot_item(&mut payload, len, boots, cookie) else {
        return BootCookie {
            cookie,
            boots,
            unrecorded: true,
        };
    };
    let written = SettingsRecord::new(&payload[..len]).and_then(|r| store.store(&r));
    BootCookie {
        cookie,
        boots,
        unrecorded: written.is_err(),
    }
}

fn unrecorded(entropy: u32) -> BootCookie {
    let mut cookie = mix(entropy, 0);
    if cookie == 0 {
        cookie = 1;
    }
    BootCookie {
        cookie,
        boots: 0,
        unrecorded: true,
    }
}

/// The boot item in the items after the fixed fields: `(boots, last
/// cookie)`. Stops at the first `0xFF` tag (the erased tail) or a
/// truncated item.
fn boot_item(mut items: &[u8]) -> Option<(u32, u32)> {
    while let [tag, len, rest @ ..] = items {
        let len = *len as usize;
        if *tag == 0xFF || rest.len() < len {
            return None;
        }
        if *tag == TAG_BOOT && len == BOOT_LEN {
            let boots = u32::from_le_bytes(rest[..4].try_into().ok()?);
            let last = u32::from_le_bytes(rest[4..8].try_into().ok()?);
            return Some((boots, last));
        }
        items = &rest[len..];
    }
    None
}

/// Write the boot item into `payload[..len]` (replacing it in place, else
/// appending it after the last item); returns the new length, `None` when
/// it does not fit.
fn put_boot_item(payload: &mut [u8], len: usize, boots: u32, cookie: u32) -> Option<usize> {
    let mut value = [0u8; BOOT_LEN];
    value[..4].copy_from_slice(&boots.to_le_bytes());
    value[4..].copy_from_slice(&cookie.to_le_bytes());
    let mut at = FIXED_LEN;
    while at + 2 <= len && payload[at] != 0xFF {
        let item_len = payload[at + 1] as usize;
        if at + 2 + item_len > len {
            break;
        }
        if payload[at] == TAG_BOOT && item_len == BOOT_LEN {
            payload[at + 2..at + 2 + BOOT_LEN].copy_from_slice(&value);
            return Some(len);
        }
        at += 2 + item_len;
    }
    // Appended where the known items end (anything unparsable after them
    // is dropped: it was not an item list this format allows).
    let end = at + 2 + BOOT_LEN;
    if end > payload.len() {
        return None;
    }
    payload[at] = TAG_BOOT;
    payload[at + 1] = BOOT_LEN as u8;
    payload[at + 2..end].copy_from_slice(&value);
    Some(end)
}

/// A 32-bit mix of `a` and `b` (murmur3's finaliser over both): distinct
/// counters give unrelated cookies.
fn mix(a: u32, b: u32) -> u32 {
    let mut h = a ^ b.wrapping_mul(0x9E37_79B9);
    h ^= h >> 16;
    h = h.wrapping_mul(0x85EB_CA6B);
    h ^= h >> 13;
    h = h.wrapping_mul(0xC2B2_AE35);
    h ^= h >> 16;
    h
}

#[cfg(test)]
mod tests {
    use super::*;
    use zigbee_runtime::settings_journal::{RamSettingsStore, SettingsError};

    #[test]
    fn consecutive_boots_never_repeat_a_cookie_without_entropy() {
        // The EFR32MG24 case: the same "entropy" on every boot.
        let mut store = RamSettingsStore::new();
        let mut seen = std::collections::HashSet::new();
        let mut last = 0;
        for n in 1..=2000 {
            let b = draw(&mut store, 0xFE5C_7C08);
            assert_eq!(b.boots, n);
            assert!(!b.unrecorded);
            assert_ne!(b.cookie, 0);
            assert_ne!(b.cookie, last, "boot {n} repeated the previous cookie");
            last = b.cookie;
            seen.insert(b.cookie);
        }
        assert_eq!(seen.len(), 2000);
    }

    #[test]
    fn the_rest_of_the_identity_record_is_kept() {
        // A format-1 record with an IEEE override and an unknown item.
        let mut payload = vec![FORMAT, 0x01, 1, 2, 3, 4, 5, 6, 7, 8, 0x21, 2, 0xAA, 0xBB];
        let mut store = RamSettingsStore::new();
        store
            .store(&SettingsRecord::new(&payload).unwrap())
            .unwrap();
        let first = draw(&mut store, 7);
        let second = draw(&mut store, 7);
        assert_eq!((first.boots, second.boots), (1, 2));
        let stored = store.load().unwrap().unwrap();
        let bytes = stored.as_slice();
        assert_eq!(&bytes[..14], &payload[..]);
        assert_eq!(bytes[14], TAG_BOOT);
        assert_eq!(boot_item(&bytes[FIXED_LEN..]), Some((2, second.cookie)));
        // The item is updated in place, not appended again.
        payload.extend_from_slice(&bytes[14..]);
        assert_eq!(bytes.len(), payload.len());
    }

    #[test]
    fn a_record_of_another_format_is_left_alone() {
        let mut store = RamSettingsStore::new();
        let newer = SettingsRecord::new(&[2, 0, 9, 9]).unwrap();
        store.store(&newer).unwrap();
        let writes = store.writes();
        let b = draw(&mut store, 0x1234);
        assert!(b.unrecorded);
        assert_eq!(b.boots, 0);
        assert_ne!(b.cookie, 0);
        assert_eq!(store.writes(), writes);
        assert_eq!(store.load().unwrap().unwrap().as_slice(), newer.as_slice());
    }

    /// A store whose flash fails.
    struct Broken;

    impl SettingsStore for Broken {
        fn load(&mut self) -> Result<Option<SettingsRecord>, SettingsError> {
            Ok(None)
        }
        fn store(&mut self, _: &SettingsRecord) -> Result<(), SettingsError> {
            Err(SettingsError::Hardware)
        }
    }

    #[test]
    fn a_failed_write_still_gives_a_cookie() {
        let b = draw(&mut Broken, 0);
        assert!(b.unrecorded);
        assert_eq!(b.boots, 1);
        assert_ne!(b.cookie, 0);
    }
}

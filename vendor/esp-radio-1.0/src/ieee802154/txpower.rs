//! ESP32-S31 TX power: the PHY library's dBm table (local patch
//! `ieee802154-s31-txpower`; also exercised by source-linked host tests).
//!
//! ESP-IDF v6.1.1 (`components/ieee802154/driver/esp_ieee802154_pib.c`,
//! `ieee802154_txpower_convert`) no longer maps dBm to the `TXPOWER`
//! register index with per-chip constants: it asks the PHY library for its
//! table (`bt_bb_get_tx_pwr_table`, one dBm value per index, ascending) and
//! takes the highest index whose power does not exceed the request. The
//! ESP32-S31 `libbtbb.a` of `esp-wifi-sys-esp32s31` exports the function.
//! esp-radio 1.0.0-beta.1 used the ESP32-C6 constants (-15..20 dBm, index
//! 3..15) for the S31; on hardware -15 dBm arrived only 6 dB below 0 dBm.

/// Index for `txpower` (dBm) in `table` (dBm per register index, ascending),
/// as ESP-IDF's `ieee802154_txpower_convert`: index 0 at or below the
/// first entry, the last index at or above the last entry, otherwise the
/// highest index whose power is not above the request. An empty table
/// (library without one) gives index 0, as ESP-IDF does after logging.
#[cfg_attr(not(esp32s31), allow(dead_code))]
pub(crate) fn index_for(txpower: i8, table: &[i8]) -> u8 {
    let Some((&first, &last)) = table.first().zip(table.last()) else {
        return 0;
    };
    let index = if txpower <= first {
        0
    } else if txpower >= last {
        table.len() - 1
    } else {
        table.iter().rposition(|&dbm| dbm <= txpower).unwrap_or(0)
    };
    index as u8
}

/// The PHY library's TX power table (empty if it has none).
#[cfg(esp32s31)]
pub(crate) fn phy_table() -> &'static [i8] {
    unsafe extern "C" {
        // libbtbb: `const int8_t *bt_bb_get_tx_pwr_table(uint8_t *length)`.
        fn bt_bb_get_tx_pwr_table(length: *mut u8) -> *const i8;
    }
    let mut length = 0u8;
    // SAFETY: the library returns a pointer to its static table and writes
    // its length; it keeps the table for the life of the program.
    let table = unsafe { bt_bb_get_tx_pwr_table(&mut length) };
    if table.is_null() || length == 0 {
        return &[];
    }
    // SAFETY: `length` entries at `table`, static (see above).
    unsafe { core::slice::from_raw_parts(table, usize::from(length)) }
}

#[cfg(test)]
mod tests {
    use super::*;

    const TABLE: [i8; 6] = [-24, -15, -6, 0, 9, 20];

    #[test]
    fn index_follows_esp_idf_conversion() {
        assert_eq!(index_for(-40, &TABLE), 0);
        assert_eq!(index_for(-24, &TABLE), 0);
        assert_eq!(index_for(-16, &TABLE), 0);
        assert_eq!(index_for(-15, &TABLE), 1);
        assert_eq!(index_for(-1, &TABLE), 2);
        assert_eq!(index_for(0, &TABLE), 3);
        assert_eq!(index_for(19, &TABLE), 4);
        assert_eq!(index_for(20, &TABLE), 5);
        assert_eq!(index_for(i8::MAX, &TABLE), 5);
    }

    #[test]
    fn empty_or_single_entry_table() {
        assert_eq!(index_for(0, &[]), 0);
        assert_eq!(index_for(-50, &[3]), 0);
        assert_eq!(index_for(50, &[3]), 0);
    }
}

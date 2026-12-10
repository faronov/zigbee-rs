//! Frame Pending for the parent role: zigbee-mac's bounded source table,
//! mirrored into ESP-IDF's source-match table.
//!
//! ESP-IDF's driver decides the Frame Pending bit of every auto-ACK in its
//! RX_DONE interrupt (`ieee802154_ack_config_pending_bit`,
//! `ieee802154/driver/esp_ieee802154_ack.c`). In
//! `ESP_IEEE802154_AUTO_PENDING_ENABLE` mode, which the PHY selects at start
//! (the driver's default, `AUTO_PENDING_DISABLE`, would set Frame Pending in
//! every ACK to a Data Request), the bit it configures is 1 exactly when the Data
//! Request's source address is in the driver's table. The table holds raw
//! over-the-air address octets (it `memcmp`s the received source field):
//! short addresses little-endian, extended addresses as
//! [`zigbee_types::IeeeAddress`] already stores them. It has no PAN ID, and
//! `CONFIG_IEEE802154_PENDING_TABLE_SIZE` entries each for short and
//! extended addresses.
//!
//! [`zigbee_mac::ack_pending::AckPendingTable`] stays the authority: it
//! validates addresses, enforces the capacity the parent core expects
//! ([`ACK_PENDING_SOURCES`]) and keys by PAN as well. The driver entry for an
//! address is added when the first source with that address is armed and
//! removed only when no armed source still uses it. The driver table is
//! updated from task context while its interrupt reads it, as ESP-IDF's own
//! OpenThread port does (`esp_openthread_radio.c`); an add or clear racing a
//! Data Request decides that one ACK either way.

use zigbee_mac::PhyError;
use zigbee_mac::ack_pending::{AckPendingError, AckPendingTable};
use zigbee_types::MacAddress;

use crate::sys;

/// Child sources whose Data Requests can be acknowledged with Frame Pending
/// at once (one per sleepy child with a queued indirect frame or an
/// association in progress), as the esp-hal backend's `ncp-capacity` table.
/// The hub must set `CONFIG_IEEE802154_PENDING_TABLE_SIZE` to at least this
/// value; a smaller driver table makes arming fail explicitly
/// ([`PhyError::Hardware`], reported as a transaction overflow).
pub const ACK_PENDING_SOURCES: usize = 64;

pub(crate) struct PendingSources {
    table: AckPendingTable<ACK_PENDING_SOURCES>,
}

/// Raw over-the-air octets of `address` (2 or 8 used) and whether it is
/// short.
fn raw(address: &MacAddress) -> ([u8; 8], bool) {
    match address {
        MacAddress::Short(_, short) => {
            let [lo, hi] = short.0.to_le_bytes();
            ([lo, hi, 0, 0, 0, 0, 0, 0], true)
        }
        MacAddress::Extended(_, ieee) => (*ieee, false),
    }
}

fn same_raw(a: &MacAddress, b: &MacAddress) -> bool {
    match (a, b) {
        (MacAddress::Short(_, x), MacAddress::Short(_, y)) => x == y,
        (MacAddress::Extended(_, x), MacAddress::Extended(_, y)) => x == y,
        _ => false,
    }
}

impl PendingSources {
    pub(crate) const fn new() -> Self {
        Self {
            table: AckPendingTable::new(),
        }
    }

    /// `RadioPhy::set_ack_frame_pending`.
    pub(crate) fn set(&mut self, source: &MacAddress, pending: bool) -> Result<(), PhyError> {
        let was_armed = self.table.contains(source);
        self.table
            .set(*source, pending)
            .map_err(|error| match error {
                // Mapped to TransactionOverflow by the parent core.
                AckPendingError::TableFull => PhyError::Hardware,
                // Mapped to InvalidParameter (as the esp-hal backend).
                AckPendingError::InvalidAddress => PhyError::InvalidChannel,
            })?;
        let (octets, is_short) = raw(source);
        if pending && !was_armed {
            // SAFETY: `octets` holds the 2 or 8 address octets.
            let result = unsafe { sys::esp_ieee802154_add_pending_addr(octets.as_ptr(), is_short) };
            if result != sys::ESP_OK {
                // Keep the two tables equal: the source is not armed.
                let _ = self.table.set(*source, false);
                return Err(PhyError::Hardware);
            }
        } else if !pending && was_armed && !self.shares_raw(source) {
            // A driver entry that is already gone is the state wanted.
            // SAFETY: as above.
            let _ = unsafe { sys::esp_ieee802154_clear_pending_addr(octets.as_ptr(), is_short) };
        }
        Ok(())
    }

    /// Another armed source (another PAN) with the same raw address.
    fn shares_raw(&self, source: &MacAddress) -> bool {
        self.table.iter().any(|entry| same_raw(entry, source))
    }

    /// `RadioPhy::clear_ack_frame_pending` (MLME-RESET) and start-up.
    pub(crate) fn clear(&mut self) {
        self.table.clear();
        // SAFETY: plain driver calls.
        unsafe {
            let _ = sys::esp_ieee802154_reset_pending_table(true);
            let _ = sys::esp_ieee802154_reset_pending_table(false);
        }
    }
}

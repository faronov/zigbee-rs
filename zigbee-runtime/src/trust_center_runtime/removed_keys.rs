//! What a coordinator that counts per key keeps of the devices it removed, or
//! lost with their network.
//!
//! A device can come back with the key it had: the same install code, or a key
//! provisioned again. Its new record goes on counting above every counter used
//! before. The limit is in the node's security record, in the field that also
//! has the one of ended networks
//! ([`PersistentSecurityState::ended_networks_aps_limit`]), so it survives a
//! restart, and a build with `global-aps-counter` starts above it, too.

use super::*;
use crate::security_store::PersistentSecurityState;

impl<S: TrustCenterDeviceStore> TrustCenterRuntime<S> {
    /// The outgoing counter a new device record starts at.
    pub(super) const fn new_key_start(&self) -> u32 {
        self.removed_keys_limit
    }

    /// Take over what an earlier start stored.
    pub(super) fn restore_removed_keys_limit(&mut self, limit: u32) {
        self.removed_keys_limit = self.removed_keys_limit.max(limit);
    }

    /// The counters of `address` count for every later record.
    pub(super) fn note_removed_key(&mut self, address: &IeeeAddress) {
        if let Some(stored) =
            live_ref(&self.state, self.live).and_then(|state| state.device(address))
        {
            self.removed_keys_limit = self.removed_keys_limit.max(limit_of(stored));
        }
    }

    /// Store the counter limit of `address` in the node's security record.
    /// Call it **before** the device is removed
    /// ([`Self::complete_pending_device_revocation`],
    /// [`Self::forget_device`]): a power cut in between leaves the limit too
    /// high, never too low. Nothing is written unless the limit rises.
    #[inline(never)]
    pub fn retain_removed_key_limit<R: SecurityStateStore>(
        &mut self,
        security_store: &mut R,
        address: &IeeeAddress,
    ) -> Result<(), TrustCenterRuntimeError> {
        self.note_removed_key(address);
        self.store_removed_keys_limit(security_store)
    }

    /// [`Self::retain_removed_key_limit`] for every device: call it before a
    /// factory reset ends the network. The devices of a runtime that did not
    /// start are read from its journal; one that cannot be read does not stop
    /// the reset.
    #[inline(never)]
    pub fn retain_all_key_limits<R: SecurityStateStore>(
        &mut self,
        security_store: &mut R,
    ) -> Result<(), TrustCenterRuntimeError> {
        let known = self.live
            || self
                .store
                .load_into(&mut self.state)
                .unwrap_or_else(|error| {
                    log::warn!("[TC] No counter limits to keep: {error:?}");
                    false
                });
        if known {
            for stored in self.state.devices() {
                self.removed_keys_limit = self.removed_keys_limit.max(limit_of(stored));
            }
        }
        if !self.live {
            // Scratch only: initialization reloads it.
            self.state.reset([0; 8]);
        }
        self.store_removed_keys_limit(security_store)
    }

    fn store_removed_keys_limit<R: SecurityStateStore>(
        &mut self,
        security_store: &mut R,
    ) -> Result<(), TrustCenterRuntimeError> {
        if let Some(mut record) = security_store.load()?
            && record.raise_ended_networks_aps_limit(self.removed_keys_limit)
        {
            security_store.store(&record)?;
        }
        Ok(())
    }
}

/// The highest counter limit of a device's key and its pending one, whose
/// range was reserved whether it was used or not.
fn limit_of(stored: &PersistentTrustCenterDevice) -> u32 {
    let pending = stored
        .pending_link_key
        .map_or(0, |pending| pending.outgoing_frame_counter_limit);
    stored.outgoing_frame_counter_limit.max(pending)
}

/// Its own frame: the security record stays out of the callers'.
#[inline(never)]
pub(super) fn stored_limit<R: SecurityStateStore>(
    security_store: &mut R,
) -> Result<u32, TrustCenterRuntimeError> {
    Ok(security_store
        .load()?
        .as_ref()
        .map_or(0, PersistentSecurityState::ended_networks_aps_limit))
}

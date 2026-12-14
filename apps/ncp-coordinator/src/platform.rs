//! Product services behind the NCP that are not the Zigbee stack or the
//! host byte stream: firmware update (`FW_*`, spec 7.9), the persisted IEEE
//! override (`SYS_SET_IEEE`, 9.4 rule 7) and PTA coexistence (`coex_*`
//! config, 11.5).
//!
//! Every method has an explicit "unsupported" default so a product only
//! implements what it really has; the NCP then answers
//! `UNSUPPORTED_COMMAND` and leaves the capability bit clear.

/// Why a platform service refused.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PlatformError {
    /// Not built into this product (`UNSUPPORTED_COMMAND`).
    Unsupported,
    /// Not allowed in the current state (`INVALID_STATE`).
    InvalidState,
    /// Malformed or out-of-range argument (`INVALID_PARAMETER`).
    InvalidParameter,
    /// Larger than the slot (`TOO_LARGE`).
    TooLarge,
    /// Different bytes at an already written offset (`CONFLICT`).
    Conflict,
    /// Flash/NV failure (`STORAGE_ERROR`).
    Storage,
    /// Unsigned or wrongly signed image, or a refused downgrade
    /// (`ACCESS_DENIED`).
    AccessDenied,
    /// Length/hash/image check failed (`SECURITY_ERROR`).
    VerifyFailed,
    /// The hardware refused (`FAILURE`).
    Hardware,
}

/// `FW_BEGIN` result.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FwBegin {
    pub max_chunk: u16,
    /// Slot being written (0/1 = `ota_0`/`ota_1`).
    pub slot: u8,
}

/// `FW_BEGIN` request.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FwImage {
    pub image_size: u32,
    /// 1 ESP app image (+ MCUboot TLVs), 2 MCUboot.
    pub format: u8,
    pub sha256: [u8; 32],
    pub version: u32,
    /// bit0 allow downgrade (development builds only).
    pub flags: u8,
}

/// `FW_GET_SLOTS` entry.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FwSlot {
    pub slot: u8,
    /// 0 empty/invalid, 1 running confirmed, 2 running on trial, 3 staged
    /// (verified, not active), 4 valid inactive.
    pub state: u8,
    pub version: u32,
    pub sha256: [u8; 32],
}

/// The outcome of a `FW_FINISH` or `FW_ACTIVATE` that may take a while:
/// done at once, or carried out in bounded steps
/// ([`NcpPlatform::fw_step`]) while the NCP keeps servicing its host link,
/// the answer going out when the last step completes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FwProgress<T> {
    /// Done; the answer goes out now.
    Done(T),
    /// Started; [`NcpPlatform::fw_step`] continues it.
    Working,
}

/// What the step of [`NcpPlatform::fw_step`] that completed the work did.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FwDone {
    /// A `FW_FINISH`: its `verify_result`, or the refusal.
    Finish(Result<u8, PlatformError>),
    /// A `FW_ACTIVATE`: the NCP reboots into the image next.
    Activate(Result<(), PlatformError>),
}

/// What [`NcpPlatform::fw_step`] did.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FwStep {
    /// Nothing runs (none started, or it ended: aborted, a new `FW_BEGIN`).
    Idle,
    /// A step was taken; more follow.
    Working,
    /// The last step: the work completed.
    Done(FwDone),
}

/// `FwSlot::state` values.
pub mod slot_state {
    pub const EMPTY: u8 = 0;
    pub const RUNNING: u8 = 1;
    pub const RUNNING_TRIAL: u8 = 2;
    pub const STAGED: u8 = 3;
    pub const INACTIVE: u8 = 4;
}

/// Product services; see the module documentation.
pub trait NcpPlatform {
    // ── Firmware (spec 7.9) ─────────────────────────────────────────

    /// Open a staging transaction for the inactive slot. Erases lazily.
    fn fw_begin(&mut self, _image: &FwImage) -> Result<FwBegin, PlatformError> {
        Err(PlatformError::Unsupported)
    }
    /// Sequential write; an identical rewrite below `next_offset` succeeds
    /// without writing, different bytes are `Conflict`. Returns the next
    /// expected offset.
    fn fw_write(&mut self, _offset: u32, _data: &[u8]) -> Result<u32, PlatformError> {
        Err(PlatformError::Unsupported)
    }
    /// Verify length, SHA-256, image format and the signature policy.
    /// `Ok(Done(0))` = verified; `Ok(Working)`: the verification continues
    /// in [`Self::fw_step`] and its result answers the request.
    fn fw_finish(&mut self) -> Result<FwProgress<u8>, PlatformError> {
        Err(PlatformError::Unsupported)
    }
    /// Mark the verified image as a trial boot; the NCP reboots afterwards.
    /// `Ok(Working)`: the activation continues in [`Self::fw_step`].
    fn fw_activate(&mut self) -> Result<FwProgress<()>, PlatformError> {
        Err(PlatformError::Unsupported)
    }
    /// One bounded step of a `FW_FINISH` or `FW_ACTIVATE` that answered
    /// [`FwProgress::Working`] (called once per pass of the NCP loop, the
    /// host link serviced between steps): [`FwStep::Done`] when it
    /// completed, [`FwStep::Idle`] when nothing runs (an owed answer is then
    /// dropped). `FW_ABORT` and `FW_BEGIN` stop it.
    fn fw_step(&mut self) -> FwStep {
        FwStep::Idle
    }
    /// Confirm the running trial image (no-op when it is already confirmed).
    fn fw_confirm(&mut self) -> Result<(), PlatformError> {
        Err(PlatformError::Unsupported)
    }
    /// Discard the staging transaction.
    fn fw_abort(&mut self) -> Result<(), PlatformError> {
        Err(PlatformError::Unsupported)
    }
    /// Describe up to `out.len()` slots; returns how many were filled.
    fn fw_slots(&mut self, _out: &mut [FwSlot]) -> Result<usize, PlatformError> {
        Err(PlatformError::Unsupported)
    }
    /// Whether `FW_*` is built in (`FW_UPDATE` capability).
    fn fw_supported(&self) -> bool {
        false
    }
    /// The running image is a trial that still needs `FW_CONFIRM`.
    fn fw_trial_pending(&self) -> bool {
        false
    }

    // ── IEEE override (spec 7.1 SYS_SET_IEEE, 9.4 rule 7) ───────────

    /// Whether a persisted override is supported (`IEEE_REWRITABLE`).
    fn ieee_rewritable(&self) -> bool {
        false
    }
    /// The factory EUI-64 (eFuse), when the product knows it.
    fn factory_ieee(&self) -> Option<[u8; 8]> {
        None
    }
    /// Persist (`Some`) or remove (`None`) the override. It takes effect
    /// at the next boot (the composition root applies it to the MAC before
    /// the stack starts).
    fn set_ieee_override(&mut self, _ieee: Option<[u8; 8]>) -> Result<(), PlatformError> {
        Err(PlatformError::Unsupported)
    }

    // ── PTA coexistence (config 0x0009/0x000A, spec 11.5) ───────────

    /// Whether the board has PTA lines and the product drives them
    /// (`PTA_COEX` capability).
    fn pta_supported(&self) -> bool {
        false
    }
    /// Enable/disable PTA arbitration (volatile) with the
    /// `coex_tx_priority_mask` bits.
    fn set_pta(&mut self, _enable: bool, _priority_mask: u8) -> Result<(), PlatformError> {
        Err(PlatformError::Unsupported)
    }
    /// Whether arbitration is really on, when the platform knows: a
    /// platform that turns PTA off on its own (fail closed after a fault)
    /// returns `Some(false)`, and `SYS_GET_STATUS` / `coex_enable` report it
    /// off. `None`: the last accepted `coex_enable` is reported.
    fn pta_active(&self) -> Option<bool> {
        None
    }

    // ── Radio (spec 7.2) ────────────────────────────────────────────

    /// The antenna-referred output the radio really produces for a
    /// `NWK_SET_TX_POWER` request of `dbm`: clamped to the product's range
    /// and rounded down to a supported step (the value then programmed).
    /// `None`: transmit power is not settable (`TX_POWER` capability off).
    fn tx_power_step(&self, _dbm: i8) -> Option<i8> {
        None
    }
    /// `max_rssi_dbm` of an energy-scan result: the inverse of the radio's
    /// mapping from channel power to the 0..=255 ED value. `i8::MIN` when
    /// the platform does not know it.
    fn energy_to_dbm(&self, _energy: u8) -> i8 {
        i8::MIN
    }
    /// The received power a frame's LQI stands for (the inverse of the
    /// radio's RSSI-to-LQI mapping), for `NWK_ACTIVE_SCAN.rssi`. `i8::MIN`
    /// when the platform does not know it.
    fn lqi_to_dbm(&self, _lqi: u8) -> i8 {
        i8::MIN
    }

    // ── Counters (spec 7.8) ─────────────────────────────────────────

    /// Main-stack use measured by stack painting, since boot: reported as
    /// `stack_high_water` (`0x0709`) and `stack_size` (`0x070A`) in the
    /// queues group (bit 6). `None`: the platform does not paint its stack
    /// (the counters are absent). Not zeroed by `DIAG_RESET_COUNTERS`: the
    /// paint below the live stack is not renewed.
    fn stack_usage(&self) -> Option<StackUsage> {
        None
    }

    /// Platform counters of the `DIAG_GET_COUNTERS` groups in `group_mask`
    /// (MAC/radio, group bit 1, `0x02xx`), each as `sink(id, value)` in id
    /// order. Called twice per response (count, then encode): the values
    /// must not depend on the call.
    fn visit_counters(&self, _group_mask: u8, _sink: &mut dyn FnMut(u16, u32)) {}
    /// `DIAG_RESET_COUNTERS` for the groups in `group_mask`.
    fn reset_counters(&mut self, _group_mask: u8) {}

    // ── Status indication (crate::status) ───────────────────────────

    /// Radio frames received and transmitted since boot (wrapping, never
    /// reset), the radio-activity source of [`crate::NcpHooks::radio_activity`].
    /// Read once per loop pass, only by a product whose hooks show the
    /// status. `None`: no counter.
    fn radio_frames(&self) -> Option<u32> {
        None
    }
}

/// [`NcpPlatform::stack_usage`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StackUsage {
    /// Deepest main-stack use since boot, in bytes (painted words found
    /// overwritten, from the stack limit up).
    pub high_water: u32,
    /// Size of the main stack region in bytes.
    pub size: u32,
}

/// The word cortex-m-rt's `paint-stack` writes over the whole main stack
/// region (`_stack_end`..`_stack_start`) before `main`
/// (`cortex_m_rt::STACK_PAINT_VALUE`).
pub const STACK_PAINT: u32 = 0xCCCC_CCCC;

/// The painted main stack region.
#[derive(Debug, Clone, Copy)]
pub struct PaintedStack {
    bottom: *const u32,
    words: usize,
}

impl PaintedStack {
    /// The region `bottom..top` (word aligned, `bottom <= top`).
    ///
    /// # Safety
    ///
    /// The region must stay readable for as long as the value is used, and
    /// must be the main stack painted with [`STACK_PAINT`] before anything
    /// ran on it (cortex-m-rt `paint-stack`), or every word reads as used.
    pub unsafe fn new(bottom: *const u32, top: *const u32) -> Self {
        Self {
            bottom,
            words: (top as usize - bottom as usize) / 4,
        }
    }

    /// Bytes from the region's top down to the deepest word found changed
    /// (scanning up from the bottom for the first word that is not the
    /// paint). A changed word that happens to equal the paint reads as
    /// unused, so the result can only err low by such words at the very
    /// bottom of the used part.
    pub fn usage(&self) -> StackUsage {
        let mut untouched = 0;
        // SAFETY: `new`'s contract: `bottom..bottom + words` is readable.
        while untouched < self.words
            && unsafe { core::ptr::read_volatile(self.bottom.add(untouched)) } == STACK_PAINT
        {
            untouched += 1;
        }
        StackUsage {
            high_water: ((self.words - untouched) * 4) as u32,
            size: (self.words * 4) as u32,
        }
    }
}

/// A product with none of the optional services.
#[derive(Debug, Default, Clone, Copy)]
pub struct NoPlatform;

impl NcpPlatform for NoPlatform {}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn painted_stack_high_water_is_the_deepest_changed_word() {
        let mut region = [STACK_PAINT; 64];
        // Used from the top down to word 40; word 45 happens to hold the
        // paint value and does not end the scan early.
        for word in &mut region[40..] {
            *word = 0x2000_0000;
        }
        region[45] = STACK_PAINT;
        let range = region.as_ptr_range();
        let stack = unsafe { PaintedStack::new(range.start, range.end) };
        assert_eq!(
            stack.usage(),
            StackUsage {
                high_water: 24 * 4,
                size: 64 * 4
            }
        );

        // Nothing left painted: the whole region reads as used.
        region[0] = 0;
        let range = region.as_ptr_range();
        let overflowed = unsafe { PaintedStack::new(range.start, range.end) };
        assert_eq!(overflowed.usage().high_water, 64 * 4);

        // An untouched region.
        let fresh = [STACK_PAINT; 8];
        let range = fresh.as_ptr_range();
        let idle = unsafe { PaintedStack::new(range.start, range.end) };
        assert_eq!(
            idle.usage(),
            StackUsage {
                high_water: 0,
                size: 32
            }
        );
    }
}

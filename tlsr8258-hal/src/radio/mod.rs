//! TLSR8258 802.15.4 radio: PHY/channel/DMA bring-up (`phy`, hardware-only)
//! plus pure, host-testable framing (`frame`). This module is the only
//! place `mac_test` needs to touch for radio I/O.

pub mod frame;
#[cfg(target_arch = "tc32")]
pub mod phy;

/// Total DMA buffer size in bytes: 5-byte header + up to 127-byte MAC PSDU +
/// HW trailer (CRC/RSSI/status), rounded up to a 16-byte DMA granule and
/// kept 4-byte aligned. Matches the sensor lab's proven `DmaBuf` size.
pub const DMA_BUF_LEN: usize = 144;
/// Maximum MAC frame length passed between the driver and upper MAC layer.
/// The IEEE 802.15.4 PSDU limit is 127 bytes including the two-byte FCS,
/// which TLSR8258 appends/removes in hardware.
pub const MAX_MAC_FRAME_LEN: usize = 125;
pub const TX_POWER_MIN_DBM: i8 = -25;
pub const TX_POWER_MAX_DBM: i8 = 10;
pub const MAX_ACK_PENDING_ADDRESSES: usize = 16;

#[cfg(any(target_arch = "tc32", test))]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum IdleRxState {
    Off,
    Armed,
}

/// The receiver as a CSMA-CA backoff restarts it.
#[cfg(any(target_arch = "tc32", test))]
trait BackoffReceiver {
    type Buffer;

    /// Take a frame that is complete or still arriving, `true` if there was
    /// one. This hands its buffer to the software and makes the other one
    /// active.
    fn finish_reception(&mut self) -> bool;
    fn stop(&mut self);
    /// The buffer the next completed frame will be read from.
    fn active_buffer(&self) -> Self::Buffer;
    fn receive_into(&mut self, buffer: Self::Buffer);
}

/// Receive during a backoff.
///
/// The buffer is chosen after `finish_reception`, which may have switched it.
/// Chosen before, the DMA wrote the next frame into one buffer while the
/// software read the other, and the frame was lost without an ACK.
#[cfg(any(target_arch = "tc32", test))]
#[inline(always)]
fn restart_reception(receiver: &mut impl BackoffReceiver) {
    let _ = receiver.finish_reception();
    receiver.stop();
    let buffer = receiver.active_buffer();
    receiver.receive_into(buffer);
}

/// Unslotted CSMA-CA parameters (`macMinBE`, `macMaxBE`,
/// `macMaxCSMABackoffs`).
#[cfg(any(target_arch = "tc32", test))]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CsmaParams {
    pub min_be: u8,
    pub max_be: u8,
    pub max_backoffs: u8,
}

#[cfg(any(target_arch = "tc32", test))]
impl CsmaParams {
    /// IEEE 802.15.4 defaults: macMinBE 3, macMaxBE 5,
    /// macMaxCSMABackoffs 4.
    pub const DEFAULT: Self = Self {
        min_be: 3,
        max_be: 5,
        max_backoffs: 4,
    };
}

/// The radio as [`csma_ca`] uses it.
#[cfg(any(target_arch = "tc32", test))]
trait CsmaRadio: BackoffReceiver {
    /// Ticks from the restart of the receiver to a valid energy reading.
    const SETTLE: u32;
    /// aUnitBackoffPeriod in ticks.
    const SLOT: u32;
    /// Ticks of the longest PPDU.
    const LONGEST_FRAME: u32;

    fn random(&mut self) -> u32;
    fn begin_backoff(&mut self, backoffs: u8);
    fn now(&self) -> u32;
    /// Hand a frame that is complete to the software.
    fn take_completed(&mut self) -> bool;
    /// Whether a frame is arriving.
    fn receiving(&self) -> bool;
    fn channel_is_clear(&mut self) -> bool;
    fn count_busy(&mut self);
    fn count_failure(&mut self);
}

/// Receive for `slots` backoff periods, so that the channel can be assessed.
///
/// A frame in the backoff is received and costs nothing: only the assessment
/// says whether the channel is busy. The backoff keeps its end unless a frame,
/// or the ACK that may follow it (aTurnaroundTime and 11 octets, 544 us), is
/// still in the way then: between the two the channel looks clear.
///
/// Behind such a frame the backoff ends `last_slot` periods later at most, at
/// random: every device that waited for the same frame would transmit at the
/// same moment otherwise. All frames together lengthen the backoff by at most
/// the longest frame and 2 + `last_slot` periods.
#[cfg(any(target_arch = "tc32", test))]
#[inline(always)]
fn wait_backoff<R: CsmaRadio>(radio: &mut R, slots: u32, last_slot: u32) {
    let start = radio.now();
    let mut until = R::SETTLE + slots * R::SLOT;
    let limit = until + R::LONGEST_FRAME + (2 + last_slot) * R::SLOT;
    loop {
        let elapsed = radio.now().wrapping_sub(start);
        if elapsed >= limit {
            return;
        }
        if radio.take_completed() {
            restart_reception(radio);
            let ack_over = elapsed + 2 * R::SLOT;
            if until < ack_over {
                until = ack_over + (radio.random() & last_slot) * R::SLOT;
            }
        } else if elapsed >= until && !radio.receiving() {
            return;
        }
    }
}

/// Unslotted CSMA-CA (IEEE 802.15.4-2006 7.5.1.4). `true`: the channel is
/// clear, transmit now. `false`: it was busy `macMaxCSMABackoffs` + 1 times.
/// The transceiver is off afterwards.
#[cfg(any(target_arch = "tc32", test))]
#[inline(always)]
fn csma_ca(radio: &mut impl CsmaRadio, csma: CsmaParams) -> bool {
    let mut backoffs = 0u8;
    let mut backoff_exponent = csma.min_be;
    loop {
        let slots = radio.random() & ((1u32 << backoff_exponent) - 1);
        radio.begin_backoff(backoffs);
        // Never turn the transceiver off under a frame being received
        // (see `finish_reception`).
        restart_reception(radio);
        wait_backoff(radio, slots, (1 << csma.min_be) - 1);
        // A frame whose preamble began during the energy samples (or one too
        // weak to raise them) is let through instead of being cut off by the
        // transmission. The clear result is as old as that frame is long
        // then, and its receiver may be sending the ACK: the channel counts
        // as busy.
        if radio.channel_is_clear() && !radio.finish_reception() {
            radio.stop();
            return true;
        }
        radio.count_busy();
        backoffs = backoffs.saturating_add(1);
        if backoffs > csma.max_backoffs {
            radio.count_failure();
            radio.stop();
            return false;
        }
        backoff_exponent = backoff_exponent.saturating_add(1).min(csma.max_be);
    }
}

/// Whether one piece of an energy measurement is over after `elapsed` ticks
/// of the `wanted` ones. A frame that is still being received is let through,
/// for at most `frame` ticks: cutting it off corrupts the next reception (see
/// `finish_reception`). After a completed one the receiver has to be started
/// again.
#[cfg(any(target_arch = "tc32", test))]
const fn energy_piece_over(
    elapsed: u32,
    wanted: u32,
    frame: u32,
    receiving: bool,
    received: bool,
) -> bool {
    received || (elapsed >= wanted && !receiving) || elapsed >= wanted.saturating_add(frame)
}

/// Whether the shared interrupt vector may service a completed reception.
///
/// The radio's own CPU sources are masked for exactly as long as a synchronous
/// operation owns the receiver.
#[cfg(any(target_arch = "tc32", test))]
#[inline(always)]
const fn irq_owns_rx(irq_mask: u32, radio_sources: u32) -> bool {
    irq_mask & radio_sources != 0
}

/// State to restore after a bounded RX/TX/CCA operation finishes.
///
/// A sleepy end device keeps the historical bounded-window behavior. A
/// router with `macRxOnWhenIdle` set must return to an armed receiver after
/// every exit, including NoData, TX timeout, and channel-access failure.
#[cfg(any(target_arch = "tc32", test))]
const fn idle_rx_state(rx_on_when_idle: bool) -> IdleRxState {
    if rx_on_when_idle {
        IdleRxState::Armed
    } else {
        IdleRxState::Off
    }
}

/// Child identity used by the turnaround-critical software ACK path.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum AckPendingAddress {
    Short { pan_id: u16, address: u16 },
    Extended { pan_id: u16, address: [u8; 8] },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AckPendingError {
    InvalidAddress,
    TableFull,
}

#[cfg(any(target_arch = "tc32", test))]
#[derive(Clone, Copy)]
struct AckPendingEntry {
    address: AckPendingAddress,
}

#[cfg(any(target_arch = "tc32", test))]
const EMPTY_ACK_PENDING_ENTRY: AckPendingEntry = AckPendingEntry {
    address: AckPendingAddress::Short {
        pan_id: 0,
        address: 0,
    },
};

#[cfg(any(target_arch = "tc32", test))]
#[derive(Clone, Copy)]
struct AckPendingTable {
    entries: [AckPendingEntry; MAX_ACK_PENDING_ADDRESSES],
    len: u8,
}

#[cfg(any(target_arch = "tc32", test))]
impl AckPendingTable {
    const fn new() -> Self {
        Self {
            entries: [EMPTY_ACK_PENDING_ENTRY; MAX_ACK_PENDING_ADDRESSES],
            len: 0,
        }
    }

    fn set(&mut self, address: AckPendingAddress, pending: bool) -> Result<(), AckPendingError> {
        if !valid_ack_pending_address(address) {
            return Err(AckPendingError::InvalidAddress);
        }
        let (index, found) = self.find(address);
        if found {
            if !pending {
                let len = self.len as usize;
                self.entries.copy_within(index + 1..len, index);
                self.entries[len - 1] = EMPTY_ACK_PENDING_ENTRY;
                self.len -= 1;
            }
            return Ok(());
        }
        if !pending {
            return Ok(());
        }
        let len = self.len as usize;
        if len == MAX_ACK_PENDING_ADDRESSES {
            return Err(AckPendingError::TableFull);
        }
        self.entries.copy_within(index..len, index + 1);
        self.entries[index] = AckPendingEntry { address };
        self.len += 1;
        Ok(())
    }

    /// Binary search over the sorted, contiguous prefix. The ACK path uses
    /// the same layout through volatile reads, so a full 16-entry scan is
    /// never needed.
    fn find(&self, address: AckPendingAddress) -> (usize, bool) {
        let mut low = 0usize;
        let mut high = self.len as usize;
        while low < high {
            let mid = low + (high - low) / 2;
            if self.entries[mid].address < address {
                low = mid + 1;
            } else {
                high = mid;
            }
        }
        (
            low,
            low < self.len as usize && self.entries[low].address == address,
        )
    }

    /// Whether `psdu` (without FCS) is an unsecured Data Request whose exact
    /// source address has indirect data pending.
    ///
    /// This runs inside the RX->TX turnaround of every Data Request, so it is
    /// inlined into the `.ram_code` ACK path and makes no out-of-line calls:
    /// a call into flash-resident code stalls on XIP fetches. The previous
    /// flash-resident parse and binary search delayed the ACK of Data Requests
    /// to 216-274 us after the frame (others: 142-147 us), and an
    /// STM32WB55 joining through the router discarded those ACKs, retried its
    /// association poll and gave up on the router.
    ///
    /// Entries are validated on insertion, so an exact match needs no further
    /// address checks; a linear scan of at most
    /// [`MAX_ACK_PENDING_ADDRESSES`] entries is cheaper in code than the
    /// ordered search.
    #[cfg(test)]
    fn data_request_pending(&self, psdu: &[u8]) -> bool {
        self.poll_ack(psdu) == Some(true)
    }

    /// The ACK path's decision for `psdu`: `None` when it is not a Data
    /// Request the table can answer, else its Frame Pending bit.
    #[cfg(test)]
    fn poll_ack(&self, psdu: &[u8]) -> Option<bool> {
        // SAFETY: every read below is bounds-checked against `psdu.len()`.
        unsafe { self.poll_ack_raw(psdu.as_ptr(), psdu.len()) }
    }

    /// [`Self::poll_ack`] over a raw PSDU.
    ///
    /// # Safety
    ///
    /// `psdu` must be valid for reads of `len` bytes.
    #[cfg(test)]
    unsafe fn poll_ack_raw(&self, psdu: *const u8, len: usize) -> Option<bool> {
        if len < 8 {
            return None;
        }
        let frame_control = unsafe { *psdu as u16 | (*psdu.add(1) as u16) << 8 };
        let destination_pan = unsafe { *psdu.add(3) as u16 | (*psdu.add(4) as u16) << 8 };
        unsafe { self.poll_ack_parsed(psdu, len, frame_control, destination_pan) }
    }

    /// The Data Request match once the frame control and destination PAN
    /// are known, which the ACK path has already read. No slice bounds
    /// checks (and their out-of-line panic calls) end up in `.ram_code`.
    ///
    /// `None`: not a Data Request this table can answer (its ACK carries
    /// Frame Pending = 0 and needs no record). `Some(pending)`: a poll and
    /// the Frame Pending bit of its ACK. `Some(false)` is recorded with the
    /// queued frame ([`ReceivedFrame::acked_without_frame_pending`]); arming
    /// its source makes the child's next poll `Some(true)`.
    ///
    /// # Safety
    ///
    /// `psdu` must be valid for reads of `len` bytes.
    #[inline(always)]
    unsafe fn poll_ack_parsed(
        &self,
        psdu: *const u8,
        len: usize,
        frame_control: u16,
        destination_pan: u16,
    ) -> Option<bool> {
        let byte = |index: usize| unsafe { *psdu.add(index) };
        let word = |index: usize| byte(index) as u16 | (byte(index + 1) as u16) << 8;
        // An unsecured, intra-PAN (PAN ID compression) MAC command with ACK
        // request, a short or extended destination (bit 11) and a short or
        // extended source (bit 15), in one compare. With PAN ID compression
        // the destination PAN is the source PAN to match; entries never hold
        // PAN 0xFFFF.
        if frame_control & 0x886F != 0x8863 {
            return None;
        }
        let offset = if frame_control & 0x0400 == 0 { 7 } else { 13 };
        let source_pan = destination_pan;
        let extended = frame_control & 0x4000 != 0;
        let address_len = if extended { 8 } else { 2 };
        if len != offset + address_len + 1
            || byte(offset + address_len) != frame::CMD_ID_DATA_REQUEST
        {
            return None;
        }
        let entries = self.entries.as_ptr();
        // `set` keeps `len <= MAX_ACK_PENDING_ADDRESSES`.
        let count = self.len as usize;
        let mut index = 0;
        while index < count {
            // SAFETY: `index < len <= MAX_ACK_PENDING_ADDRESSES`.
            let hit = match unsafe { &(*entries.add(index)).address } {
                AckPendingAddress::Short { pan_id, address } => {
                    !extended && *pan_id == source_pan && *address == word(offset)
                }
                AckPendingAddress::Extended { pan_id, address } => {
                    let mut equal = extended && *pan_id == source_pan;
                    let mut at = 0;
                    while equal && at < 8 {
                        equal = address[at] == byte(offset + at);
                        at += 1;
                    }
                    equal
                }
            };
            if hit {
                return Some(true);
            }
            index += 1;
        }
        Some(false)
    }

    #[cfg(test)]
    fn frame_pending(&self, psdu: &[u8]) -> bool {
        let pending =
            data_request_source(psdu).is_some_and(|source| self.frame_pending_for(source));
        // The ACK-path lookup only accepts intra-PAN (PAN ID compression)
        // Data Requests; elsewhere it must agree with the reference parser.
        if psdu.first().is_some_and(|control| control & 0x40 != 0) {
            assert_eq!(
                self.data_request_pending(psdu),
                pending,
                "the ACK-path lookup must agree with the parsed lookup"
            );
        } else {
            assert!(!self.data_request_pending(psdu));
        }
        pending
    }

    #[cfg(test)]
    fn frame_pending_for(&self, source: AckPendingAddress) -> bool {
        self.find(source).1
    }

    #[cfg(test)]
    fn clear(&mut self) {
        self.entries = [EMPTY_ACK_PENDING_ENTRY; MAX_ACK_PENDING_ADDRESSES];
        self.len = 0;
    }
}

#[cfg(any(target_arch = "tc32", test))]
fn valid_ack_pending_address(address: AckPendingAddress) -> bool {
    match address {
        AckPendingAddress::Short { pan_id, address } => pan_id != 0xFFFF && address < 0xFFF8,
        AckPendingAddress::Extended { pan_id, address } => pan_id != 0xFFFF && address != [0xFF; 8],
    }
}

#[cfg(any(target_arch = "tc32", test))]
const fn remaining_settle_ticks(rx_complete_ticks: u32, now_ticks: u32, settle_ticks: u32) -> u32 {
    settle_ticks.saturating_sub(now_ticks.wrapping_sub(rx_complete_ticks))
}

#[cfg(any(target_arch = "tc32", test))]
const fn ack_frame_control(frame_pending: bool) -> u8 {
    if frame_pending { 0x12 } else { 0x02 }
}

/// Return the exact child identity from a valid, unsecured Data Request.
/// Reference parser for the tests of the ACK-path lookup.
#[cfg(test)]
fn data_request_source(psdu: &[u8]) -> Option<AckPendingAddress> {
    if psdu.len() < 8 {
        return None;
    }
    let frame_control = u16::from_le_bytes([psdu[0], psdu[1]]);
    if frame_control & 0x07 != 0x03
        || frame_control & (1 << 3) != 0
        || frame_control & (1 << 5) == 0
    {
        return None;
    }
    let destination_mode = (frame_control >> 10) & 0x03;
    let source_mode = (frame_control >> 14) & 0x03;
    if !matches!(destination_mode, 2 | 3) || !matches!(source_mode, 2 | 3) {
        return None;
    }

    let mut offset = 3;
    let destination_pan =
        u16::from_le_bytes([*psdu.get(offset)?, *psdu.get(offset.checked_add(1)?)?]);
    offset += 2;
    offset += match destination_mode {
        2 => 2,
        3 => 8,
        _ => return None,
    };

    let source_pan = if frame_control & (1 << 6) != 0 {
        destination_pan
    } else {
        let pan = u16::from_le_bytes([*psdu.get(offset)?, *psdu.get(offset.checked_add(1)?)?]);
        offset += 2;
        pan
    };
    if source_pan != destination_pan || source_pan == 0xFFFF {
        return None;
    }

    let source = match source_mode {
        2 => {
            let address =
                u16::from_le_bytes([*psdu.get(offset)?, *psdu.get(offset.checked_add(1)?)?]);
            offset += 2;
            AckPendingAddress::Short {
                pan_id: source_pan,
                address,
            }
        }
        3 => {
            let end = offset.checked_add(8)?;
            let mut address = [0u8; 8];
            address.copy_from_slice(psdu.get(offset..end)?);
            offset = end;
            AckPendingAddress::Extended {
                pan_id: source_pan,
                address,
            }
        }
        _ => return None,
    };
    if !valid_ack_pending_address(source)
        || psdu.len() != offset.checked_add(1)?
        || psdu[offset] != frame::CMD_ID_DATA_REQUEST
    {
        return None;
    }
    Some(source)
}

// Official TLSR8258 RF_PowerTypeDef levels, expressed as centi-dBm and the
// register value consumed by rf_set_power_level().
#[cfg(any(target_arch = "tc32", test))]
const TX_POWER_LEVELS: &[(i16, u8)] = &[
    (1046, 63),
    (1029, 61),
    (1001, 58),
    (981, 56),
    (948, 53),
    (924, 51),
    (897, 49),
    (873, 47),
    (844, 45),
    (813, 43),
    (779, 41),
    (741, 39),
    (702, 37),
    (660, 35),
    (614, 33),
    (565, 31),
    (513, 29),
    (457, 27),
    (394, 25),
    (323, 23),
    (301, 0x80 | 63),
    (281, 0x80 | 61),
    (261, 0x80 | 59),
    (239, 0x80 | 57),
    (199, 0x80 | 54),
    (173, 0x80 | 52),
    (145, 0x80 | 50),
    (117, 0x80 | 48),
    (90, 0x80 | 46),
    (58, 0x80 | 44),
    (4, 0x80 | 41),
    (-14, 0x80 | 40),
    (-97, 0x80 | 36),
    (-142, 0x80 | 34),
    (-189, 0x80 | 32),
    (-248, 0x80 | 30),
    (-303, 0x80 | 28),
    (-361, 0x80 | 26),
    (-426, 0x80 | 24),
    (-503, 0x80 | 22),
    (-581, 0x80 | 20),
    (-667, 0x80 | 18),
    (-765, 0x80 | 16),
    (-865, 0x80 | 14),
    (-989, 0x80 | 12),
    (-1140, 0x80 | 10),
    (-1329, 0x80 | 8),
    (-1588, 0x80 | 6),
    (-1927, 0x80 | 4),
    (-2518, 0x80 | 2),
];

#[cfg(any(target_arch = "tc32", test))]
fn tx_power_register_value(dbm: i8) -> Option<u8> {
    if !(TX_POWER_MIN_DBM..=TX_POWER_MAX_DBM).contains(&dbm) {
        return None;
    }

    let requested = i32::from(dbm) * 100;
    TX_POWER_LEVELS
        .iter()
        .min_by_key(|(centi_dbm, _)| (i32::from(*centi_dbm) - requested).abs())
        .map(|(_, register)| *register)
}

#[cfg(any(target_arch = "tc32", test))]
fn tx_power_register_fields(level: u8) -> (bool, u8, u8) {
    (level & 0x80 != 0, (level & 0x01) << 7, (level >> 1) & 0x1F)
}

/// RF DMA buffer wrapper. `repr(align(4))` is required by the TLSR8258 DMA
/// engine (see `memory.x`'s `.rf_dma` section, which is checked post-link
/// for 4-byte alignment by `scripts/tlsr8258.sh verify_layout`).
#[repr(align(4))]
pub struct DmaBuf(pub [u8; DMA_BUF_LEN]);

#[cfg(any(target_arch = "tc32", test))]
fn dma_buffer_layout_valid(addresses: [u32; 4]) -> bool {
    for (index, address) in addresses.iter().enumerate() {
        if address % 4 != 0 {
            return false;
        }
        for other in addresses.iter().skip(index + 1) {
            let (low, high) = if address < other {
                (*address, *other)
            } else {
                (*other, *address)
            };
            if high - low < DMA_BUF_LEN as u32 {
                return false;
            }
        }
    }
    true
}

#[derive(Clone, Copy, Debug)]
pub struct ReceivedFrame {
    data: [u8; MAX_MAC_FRAME_LEN],
    /// Length (bits 6..0) and [`Self::acked_without_frame_pending`] (bit 7,
    /// [`POLL_ACKED_WITHOUT_FRAME_PENDING`]): no extra byte per queue slot.
    len: u8,
    pub lqi: u8,
    pub rssi: i8,
}

/// Bit 7 of [`ReceivedFrame`]'s length byte (frames are at most
/// [`MAX_MAC_FRAME_LEN`] = 125 bytes).
const POLL_ACKED_WITHOUT_FRAME_PENDING: u8 = 0x80;
const _: () = assert!(MAX_MAC_FRAME_LEN < POLL_ACKED_WITHOUT_FRAME_PENDING as usize);

impl ReceivedFrame {
    /// Empty frame used to initialize the bounded receive queue's storage.
    /// Never observable: [`RxQueue::pop`] only returns slots that
    /// [`RxQueue::push`] has written.
    #[cfg(any(target_arch = "tc32", test))]
    const EMPTY: Self = Self {
        data: [0; MAX_MAC_FRAME_LEN],
        len: 0,
        lqi: 0,
        rssi: 0,
    };

    /// Build a frame value from an already length-validated MAC PSDU.
    #[cfg(any(target_arch = "tc32", test))]
    fn new(psdu: &[u8], lqi: u8, rssi: i8) -> Self {
        let len = if psdu.len() > MAX_MAC_FRAME_LEN {
            MAX_MAC_FRAME_LEN
        } else {
            psdu.len()
        };
        let mut data = [0u8; MAX_MAC_FRAME_LEN];
        data[..len].copy_from_slice(&psdu[..len]);
        Self {
            data,
            len: len as u8,
            lqi,
            rssi,
        }
    }

    pub fn as_slice(&self) -> &[u8] {
        &self.data[..self.len()]
    }

    pub fn len(&self) -> usize {
        (self.len & !POLL_ACKED_WITHOUT_FRAME_PENDING) as usize
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// The frame is a Data Request that the interrupt ACK path matched
    /// against the Frame Pending table and acknowledged with Frame Pending =
    /// 0: the child turned its receiver off, so a frame queued after that
    /// ACK must wait for its next poll. The decision is recorded with the
    /// frame when the ACK is sent, never looked up later, once a parent has
    /// enabled the record ([`Radio::record_poll_acks`]).
    pub fn acked_without_frame_pending(&self) -> bool {
        self.len & POLL_ACKED_WITHOUT_FRAME_PENDING != 0
    }

    /// OR `poll_flag` ([`POLL_ACKED_WITHOUT_FRAME_PENDING`] or 0) into the
    /// length byte: the ACK path's record for this frame.
    #[cfg(any(target_arch = "tc32", test))]
    fn add_poll_flag(&mut self, poll_flag: u8) {
        self.len |= poll_flag;
    }
}

#[derive(Clone, Copy, Debug)]
pub enum RawRxOutcome {
    Frame(ReceivedFrame),
    InvalidLength,
    InvalidCrc,
}

/// Local MAC identity the bounded receive queue consults when it has to
/// choose which frame to lose under overload.
///
/// This is the same identity [`Radio::set_ack_filter`] already publishes for
/// the software-ACK path, so no new configuration surface is introduced.
#[cfg(any(target_arch = "tc32", test))]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct RxAddressFilter {
    pan_id: u16,
    short_address: u16,
    extended_address: [u8; 8],
    enabled: bool,
}

/// Retention class of a received frame, ordered lowest-value = first to be
/// sacrificed when the bounded receive queue is full.
///
/// Derived from the IEEE 802.15.4 MAC header alone (frame type + addressing
/// fields, at most 13 bytes). No NWK/APS/ZCL parsing happens here, and the
/// classification runs *after* the software ACK has already been sent, so it
/// cannot extend the 192 us RX->ACK turnaround.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
#[repr(u8)]
pub enum RxPriority {
    /// Provably not ours: another PAN, a unicast to some other node, or a
    /// malformed / reserved MAC header. Never queued (see
    /// [`rx_queue_admits`]).
    Foreign = 0,
    /// MAC acknowledgement captured outside a synchronous ACK window, while
    /// the local identity is known.
    ///
    /// Every transmit path consumes its own ACK synchronously inside the
    /// HAL's ACK wait, so an ACK that reaches the interrupt queue is either
    /// another node's or arrived after its transmit already gave up. Never
    /// queued (see [`rx_queue_admits`]).
    Ack = 1,
    /// Broadcast, or a frame with no destination addressing (beacons,
    /// coordinator-directed frames). Cannot be proven irrelevant.
    Broadcast = 2,
    /// Unicast to this node's PAN + short or extended address.
    Local = 3,
}

/// Classify `psdu` for the bounded receive queue's overload policy.
///
/// Deliberately conservative: anything that cannot be *proven* to belong to
/// another node keeps at least [`RxPriority::Broadcast`], and while the
/// local identity is unknown (`enabled == false`, or PAN id still 0xFFFF
/// during scan/association) every frame is classified [`RxPriority::Local`]
/// so the queue degrades to plain FIFO instead of guessing.
#[cfg(any(target_arch = "tc32", test))]
fn classify_rx_priority(psdu: &[u8], filter: &RxAddressFilter) -> RxPriority {
    // Frame Control (2) + sequence number (1) is the shortest legal MAC
    // header. Anything shorter is malformed; it cannot be an ACK for us.
    if psdu.len() < 3 {
        return RxPriority::Foreign;
    }
    let frame_control = u16::from_le_bytes([psdu[0], psdu[1]]);
    let frame_type = frame_control & 0x07;
    // Reserved frame types (0b100..0b111) are not IEEE 802.15.4-2006 frames.
    if frame_type > 0x03 {
        return RxPriority::Foreign;
    }
    if !filter.enabled || filter.pan_id == 0xFFFF {
        return RxPriority::Local;
    }
    // Frame type 0b010 = Acknowledgement. An ACK carries no addressing, so
    // it cannot outrank traffic known to be addressed to this node. ACKs
    // expected by a local transmission are consumed synchronously and do not
    // normally pass through this interrupt queue.
    if frame_type == 0x02 {
        return RxPriority::Ack;
    }

    let destination_mode = (frame_control >> 10) & 0x03;
    let source_mode = (frame_control >> 14) & 0x03;
    match destination_mode {
        // No destination addressing: a beacon, or a frame implicitly
        // addressed to the PAN coordinator. Never provably foreign.
        0x00 => {
            if source_mode == 0x00 {
                // Neither address present and not an ACK: malformed.
                RxPriority::Foreign
            } else {
                RxPriority::Broadcast
            }
        }
        // 0b01 is reserved by IEEE 802.15.4-2006.
        0x01 => RxPriority::Foreign,
        0x02 => {
            let Some(bytes) = psdu.get(3..7) else {
                return RxPriority::Foreign;
            };
            let destination_pan = u16::from_le_bytes([bytes[0], bytes[1]]);
            if destination_pan != filter.pan_id && destination_pan != 0xFFFF {
                return RxPriority::Foreign;
            }
            let destination = u16::from_le_bytes([bytes[2], bytes[3]]);
            if destination == 0xFFFF {
                RxPriority::Broadcast
            } else if filter.short_address < 0xFFF8 && destination == filter.short_address {
                RxPriority::Local
            } else {
                RxPriority::Foreign
            }
        }
        _ => {
            let Some(bytes) = psdu.get(3..13) else {
                return RxPriority::Foreign;
            };
            let destination_pan = u16::from_le_bytes([bytes[0], bytes[1]]);
            if destination_pan != filter.pan_id && destination_pan != 0xFFFF {
                return RxPriority::Foreign;
            }
            if bytes[2..10] == filter.extended_address {
                RxPriority::Local
            } else {
                RxPriority::Foreign
            }
        }
    }
}

/// Whether a classified frame may take a slot in the interrupt receive queue.
///
/// On the always-on TB-04 router 87% of the length/CRC-valid frames on
/// channel 15 were other nodes' MAC ACKs and unicasts to other nodes or
/// PANs. Admitting them made the 16 slots overflow while upper layers were
/// busy (NWK broadcast/RREQ jitter waits, transmits, frame processing), and
/// the outright drops then hit the broadcasts and frames this router must
/// act on. No consumer can use those frames: the MAC drops every frame that
/// fails its destination check and consumes ACKs inside its own transmit,
/// so rejecting them here, after the software ACK was already sent, changes
/// nothing above the HAL except that relevant frames are no longer lost.
///
/// While the local identity is unknown or reception is promiscuous,
/// [`classify_rx_priority`] reports every well-formed frame as
/// [`RxPriority::Local`], so only malformed headers are rejected and scans
/// still see every beacon.
#[cfg(any(target_arch = "tc32", test))]
fn rx_queue_admits(priority: RxPriority) -> bool {
    priority > RxPriority::Ack
}

/// Slot count of the bounded interrupt receive queue.
///
/// Sized from the five-hour channel-15 TB-04 capture rather than guessed:
/// 463 720 decoded frames in ~18 000 s is a 26 frames/s mean, and the
/// application's longest un-drained gap (CSMA backoff + TX + 8 ms ACK wait +
/// `process_incoming`) is on the order of 100 ms. Sixteen 128-byte slots
/// (2 KiB of the 64 KiB SRAM) cover ~600 ms at the observed mean rate and a
/// 16-frame back-to-back burst. [`RxDiagnostics::queue_high_water`] reports
/// the depth actually reached so this bound stays measured instead of
/// re-guessed.
///
/// That sizing assumed every valid frame takes a slot. A lab build on the
/// joined TB-04 router measured un-drained gaps of up to ~800 ms (NWK
/// broadcast jitter busy-waits and frame processing), which no affordable
/// slot count covers at 26 frames/s. With [`rx_queue_admits`] only the
/// ~1 frame/s this router can use is queued, so 16 slots cover such a gap
/// with a wide margin and no longer need to grow.
#[cfg(any(target_arch = "tc32", test))]
const IRQ_RX_QUEUE_CAPACITY: usize = 16;

/// Outcome of one [`RxQueue::push`].
#[cfg(any(target_arch = "tc32", test))]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum RxQueuePush {
    /// There was room; nothing was lost.
    Queued,
    /// The queue was full and a strictly lower-priority queued frame was
    /// sacrificed so this one could be kept.
    Evicted,
    /// The queue was full of frames at least as important as this one, so
    /// this frame was dropped.
    Dropped,
}

/// Bounded, priority-aware receive queue drained by the polled MAC windows
/// and filled by [`handle_irq`].
///
/// Ordering is strict FIFO while there is room, which is the only behavior
/// the MAC ever observes on an idle channel. Under overload the queue
/// sacrifices the oldest strictly-lower-priority frame instead of the newest
/// arrival, because the newest arrival is the one the upper layers are
/// usually waiting for (a ZDO/APS frame addressed to us) while the stale
/// entries are broadcasts this node only has to relay.
///
/// Frames that can never reach a consumer do not get here at all: see
/// [`rx_queue_admits`].
///
/// `order` is a permutation of every slot index: positions
/// `head..head + len` are occupied and the remainder are free, so an
/// eviction only shifts single-byte indices and never copies frame bytes.
/// Each entry is stored XORed with its own array index, so the all-zero
/// value is the identity permutation and the 2 KiB queue is zero-initialised
/// `.bss` instead of a `.data` image copied out of flash at boot.
#[cfg(any(target_arch = "tc32", test))]
struct RxQueue {
    slots: [ReceivedFrame; IRQ_RX_QUEUE_CAPACITY],
    priorities: [RxPriority; IRQ_RX_QUEUE_CAPACITY],
    order: [u8; IRQ_RX_QUEUE_CAPACITY],
    head: u8,
    len: u8,
    high_water: u8,
    overflow: u32,
    evicted: u32,
}

#[cfg(any(target_arch = "tc32", test))]
impl RxQueue {
    /// All-zero, so a `static` of this type is placed in `.bss`.
    const fn new() -> Self {
        Self {
            slots: [ReceivedFrame::EMPTY; IRQ_RX_QUEUE_CAPACITY],
            priorities: [RxPriority::Foreign; IRQ_RX_QUEUE_CAPACITY],
            order: [0; IRQ_RX_QUEUE_CAPACITY],
            head: 0,
            len: 0,
            high_water: 0,
            overflow: 0,
            evicted: 0,
        }
    }

    /// Slot index stored at `order` array index `index`.
    fn order_get(&self, index: usize) -> u8 {
        self.order[index] ^ index as u8
    }

    fn order_set(&mut self, index: usize, slot: u8) {
        self.order[index] = slot ^ index as u8;
    }

    fn slot_at(&self, position: usize) -> usize {
        self.order_get((self.head as usize + position) % IRQ_RX_QUEUE_CAPACITY) as usize
    }

    fn push(&mut self, frame: ReceivedFrame, priority: RxPriority) -> RxQueuePush {
        let len = self.len as usize;
        if len == IRQ_RX_QUEUE_CAPACITY {
            self.overflow = self.overflow.wrapping_add(1);
            let Some(victim) = self.victim_for(priority) else {
                return RxQueuePush::Dropped;
            };
            // Rotate the evicted slot index out of the occupied region and
            // into the (currently empty) free region at the tail. Only
            // `u8` indices move; the 128-byte frame bodies stay put.
            let head = self.head as usize;
            let evicted_slot = self.order_get((head + victim) % IRQ_RX_QUEUE_CAPACITY);
            let mut position = victim;
            while position + 1 < len {
                let next = self.order_get((head + position + 1) % IRQ_RX_QUEUE_CAPACITY);
                self.order_set((head + position) % IRQ_RX_QUEUE_CAPACITY, next);
                position += 1;
            }
            self.order_set((head + len - 1) % IRQ_RX_QUEUE_CAPACITY, evicted_slot);
            self.len -= 1;
            self.evicted = self.evicted.wrapping_add(1);
            self.store(frame, priority);
            return RxQueuePush::Evicted;
        }
        self.store(frame, priority);
        RxQueuePush::Queued
    }

    /// Whether [`Self::push`] would drop an arrival of `priority` outright:
    /// the queue is full and holds no strictly lower-priority victim. When
    /// full every slot is occupied, so the whole priority array is live.
    #[inline(always)]
    fn would_drop(&self, priority: RxPriority) -> bool {
        self.len as usize == IRQ_RX_QUEUE_CAPACITY
            && self.priorities.iter().all(|&queued| queued >= priority)
    }

    /// Oldest queued entry among those of the *lowest* priority present,
    /// but only if that priority is strictly below the arriving frame's.
    ///
    /// Picking the global minimum (rather than the first entry that merely
    /// happens to be lower) preserves all higher-value local and broadcast
    /// traffic while sacrificing the stalest provably foreign frame first.
    /// A linear scan over at most 16 one-byte priorities is a handful of
    /// cycles and runs only when the queue is already full.
    fn victim_for(&self, priority: RxPriority) -> Option<usize> {
        let mut victim: Option<(usize, RxPriority)> = None;
        for position in 0..self.len as usize {
            let candidate = self.priorities[self.slot_at(position)];
            if candidate >= priority {
                continue;
            }
            match victim {
                Some((_, lowest)) if lowest <= candidate => {}
                _ => victim = Some((position, candidate)),
            }
        }
        victim.map(|(position, _)| position)
    }

    fn store(&mut self, frame: ReceivedFrame, priority: RxPriority) {
        let slot = self.slot_at(self.len as usize);
        self.slots[slot] = frame;
        self.priorities[slot] = priority;
        self.len += 1;
        if self.len > self.high_water {
            self.high_water = self.len;
        }
    }

    fn pop(&mut self) -> Option<ReceivedFrame> {
        if self.len == 0 {
            return None;
        }
        let slot = self.slot_at(0);
        self.head = ((self.head as usize + 1) % IRQ_RX_QUEUE_CAPACITY) as u8;
        self.len -= 1;
        Some(self.slots[slot])
    }

    fn clear(&mut self) {
        self.head = 0;
        self.len = 0;
    }

    /// Cumulative frames lost at this queue, and how many of those losses
    /// were low-priority evictions that saved a more important arrival.
    #[cfg(test)]
    const fn counters(&self) -> (u32, u32, u8) {
        (self.overflow, self.evicted, self.high_water)
    }

    #[cfg(test)]
    fn len(&self) -> usize {
        self.len as usize
    }
}

/// Bounded receive-path counters.
///
/// These attribute a missing MAC acknowledgement to a specific stage of the
/// receive path from a single RAM read, without any per-frame logging that
/// would perturb the turnaround-critical software-ACK sequence:
///
/// - `frames_valid` far below the number of frames the sniffer saw on air
///   while `invalid_length` and `invalid_crc` stay near zero means the
///   baseband never reported those frames at all: RX was disabled, still
///   in TX/RX turnaround, or on the wrong channel.
/// - `invalid_length` / `invalid_crc` rising with the loss means frames do
///   reach the DMA buffer but fail the TLSR8258 length/CRC gate before any
///   ACK decision is made.
/// - `dma_incomplete` counts frames whose baseband end-of-packet flag was
///   observed while the RX DMA transfer-complete latch was still clear,
///   i.e. the buffer was consumed while the DMA writeback was still in
///   flight. A non-zero value here alongside `invalid_length` identifies a
///   DMA writeback race rather than a radio sensitivity problem.
/// - `queue_overflow` counts frames the bounded interrupt queue could not
///   keep because upper layers did not drain it in time.
/// - `queue_evicted` is the subset of `queue_overflow` where the lost frame
///   was a strictly lower-priority one that was sacrificed to keep a newly
///   arrived ACK or locally addressed frame. `queue_overflow -
///   queue_evicted` is therefore the number of arrivals dropped outright,
///   which is the number that must stay near zero.
/// - `queue_high_water` is the deepest the queue ever got. It is the
///   measurement that justifies (or refutes) `IRQ_RX_QUEUE_CAPACITY`: a
///   value that never approaches the capacity means the bound is generous,
///   and a value pinned at the capacity alongside a rising
///   `queue_overflow - queue_evicted` means it is too small.
/// - `ack_withheld` counts ACK-requested frames for this node whose software
///   ACK was withheld because the queue would have dropped them outright.
///   Each is also counted in `queue_overflow`; the sender's MAC retries
///   deliver it once the queue drains. Without this counter a withheld ACK
///   could only be inferred from `queue_evicted` staying 0.
/// - `serviced_irq` versus `serviced_polled` shows which servicing path is
///   actually running; `serviced_irq == 0` on an `rx_on_when_idle` router
///   means the RF interrupt is not reaching [`handle_irq`].
///
/// Frames that fail the length or CRC gate are counted in `invalid_length` /
/// `invalid_crc` and are *not* queued: no consumer acts on them, and on a
/// busy channel they were 14% of all completions, i.e. 14% of the queue
/// slots that used to be spent on frames nothing could ever use.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct RxDiagnostics {
    pub frames_valid: u32,
    pub invalid_length: u32,
    pub invalid_crc: u32,
    pub dma_incomplete: u32,
    pub queue_overflow: u32,
    pub queue_evicted: u32,
    pub queue_high_water: u8,
    pub serviced_irq: u32,
    pub serviced_polled: u32,
    /// ACK-requested frames for this node whose software ACK was withheld
    /// because the receive queue would have dropped them. Each one is also
    /// counted in `queue_overflow`; the sender's MAC retries deliver it.
    pub ack_withheld: u32,
}

/// Exclusive handle to the TLSR8258 radio/DMA engine.
///
/// TLSR8258 has one RF block and this HAL uses fixed application-linked DMA
/// storage, so production code should obtain the handle with [`Radio::take`].
pub struct Radio {
    _private: (),
}

#[cfg(target_arch = "tc32")]
static mut RADIO_TAKEN: u8 = 0;

impl Radio {
    #[cfg(target_arch = "tc32")]
    pub fn take() -> Option<Self> {
        let acquired = crate::mmio::with_irqs_disabled(|| unsafe {
            let ptr = core::ptr::addr_of_mut!(RADIO_TAKEN);
            if core::ptr::read_volatile(ptr) != 0 {
                return false;
            }
            core::ptr::write_volatile(ptr, 1);
            true
        });
        if !acquired {
            return None;
        }
        Some(Self { _private: () })
    }

    /// Bypass singleton acquisition. The caller must guarantee that no other
    /// radio handle or legacy free-function user can access the RF block.
    #[cfg(target_arch = "tc32")]
    pub unsafe fn steal() -> Self {
        unsafe {
            core::ptr::write_volatile(core::ptr::addr_of_mut!(RADIO_TAKEN), 1);
        }
        Self { _private: () }
    }

    #[cfg(target_arch = "tc32")]
    pub fn init(&mut self) {
        hw::init();
    }

    /// Quiesce the RF block before the MCU enters a retention sleep mode.
    ///
    /// Retention wake does not preserve the RF/DMA register state. Call
    /// [`Radio::init`] after wake before using the radio again.
    #[cfg(target_arch = "tc32")]
    pub fn prepare_for_sleep(&mut self) {
        hw::prepare_for_sleep();
    }

    #[cfg(target_arch = "tc32")]
    pub fn set_channel(&mut self, channel: u8) {
        hw::set_channel(channel);
    }

    #[cfg(target_arch = "tc32")]
    pub fn set_tx_power(&mut self, dbm: i8) -> bool {
        let Some(level) = tx_power_register_value(dbm) else {
            return false;
        };
        phy::set_tx_power_level(level);
        true
    }

    /// Program the software-ACK identity; the interrupt receive queue then
    /// admits only frames that can be addressed to this node.
    #[cfg(target_arch = "tc32")]
    pub fn set_ack_filter(&mut self, pan_id: u16, short_address: u16, extended_address: [u8; 8]) {
        hw::set_ack_filter(pan_id, short_address, extended_address);
    }

    /// Admit every well-formed frame to the interrupt receive queue until
    /// the next [`Self::set_ack_filter`]; the ACK identity is kept.
    #[cfg(target_arch = "tc32")]
    pub fn set_rx_promiscuous(&mut self) {
        hw::set_rx_promiscuous();
    }

    /// Keep the PHY armed between bounded MAC operations.
    ///
    /// In this mode RX completion is serviced by the RF/DMA interrupt while
    /// upper layers are running. Received frames are retained in a bounded
    /// HAL queue and delivered by the next receive slice.
    #[cfg(target_arch = "tc32")]
    pub fn set_rx_on_when_idle(&mut self, enabled: bool) {
        hw::set_rx_on_when_idle(enabled);
    }

    /// Set or clear Frame Pending for ACKs to one child's Data Requests.
    #[cfg(target_arch = "tc32")]
    pub fn set_ack_frame_pending(
        &mut self,
        child: AckPendingAddress,
        pending: bool,
    ) -> Result<(), AckPendingError> {
        hw::set_ack_frame_pending(child, pending)
    }

    #[cfg(target_arch = "tc32")]
    pub fn clear_ack_frame_pending(&mut self) {
        hw::clear_ack_frame_pending();
    }

    /// Record, with every queued Data Request the interrupt ACK path
    /// answered with Frame Pending = 0, that decision
    /// ([`ReceivedFrame::acked_without_frame_pending`]). A parent MAC turns
    /// it on once, before it receives; it survives [`Radio::init`]. An end
    /// device never calls this, which lets the Data Request check compile out
    /// of its RAM-resident ACK path.
    #[cfg(target_arch = "tc32")]
    pub fn record_poll_acks(&mut self) {
        hw::record_poll_acks();
    }

    #[cfg(target_arch = "tc32")]
    pub fn transmit(&mut self, frame: &[u8]) -> TxOutcome {
        hw::send_mac_frame(frame)
    }

    /// Unslotted CSMA-CA with `csma`, one transmission and, when
    /// `ack_wait_ticks` is non-zero, a wait for the Imm-Ack matching the
    /// frame's sequence number.
    ///
    /// Returns `Ok(Some(frame_pending))` for the matching ACK and `Ok(None)`
    /// for a sent frame without an ACK wait or without an ACK in the window.
    /// Every other valid frame heard during the backoff or the ACK window is
    /// queued (and ISR-path ACKed) for the next receive window. `Err` is never
    /// [`TxOutcome::Sent`].
    #[cfg(target_arch = "tc32")]
    pub fn transmit_csma(
        &mut self,
        frame: &[u8],
        csma: CsmaParams,
        ack_wait_ticks: u32,
    ) -> Result<Option<bool>, TxOutcome> {
        hw::send_mac_frame_csma(frame, csma, ack_wait_ticks)
    }

    #[cfg(target_arch = "tc32")]
    pub fn receive_raw_for(
        &mut self,
        timeout_ticks: u32,
        max_frames: u16,
        on_frame: impl FnMut(RawRxOutcome),
    ) -> u32 {
        hw::rx_raw_window_for(timeout_ticks, max_frames, on_frame)
    }

    #[cfg(target_arch = "tc32")]
    pub fn receive_raw_until(
        &mut self,
        timeout_ticks: u32,
        max_frames: u16,
        on_frame: impl FnMut(RawRxOutcome) -> bool,
    ) -> u32 {
        hw::rx_raw_window_until(timeout_ticks, max_frames, on_frame)
    }

    /// Highest energy on the channel within the next `ticks`, as an ED value.
    /// Returns within 7 ms: repeat it for a longer measurement.
    #[cfg(target_arch = "tc32")]
    pub fn measure_energy(&mut self, ticks: u32) -> u8 {
        hw::measure_energy(ticks)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tx_power_mapping_uses_nearest_official_level() {
        assert_eq!(tx_power_register_value(10), Some(58));
        assert_eq!(tx_power_register_value(3), Some(0x80 | 63));
        assert_eq!(tx_power_register_value(0), Some(0x80 | 41));
        assert_eq!(tx_power_register_value(-10), Some(0x80 | 12));
        assert_eq!(tx_power_register_value(-25), Some(0x80 | 2));
    }

    #[test]
    fn tx_power_mapping_rejects_unsupported_range() {
        assert_eq!(tx_power_register_value(TX_POWER_MAX_DBM + 1), None);
        assert_eq!(tx_power_register_value(TX_POWER_MIN_DBM - 1), None);
    }

    #[test]
    fn tx_power_fields_match_official_register_layout() {
        assert_eq!(tx_power_register_fields(0x80 | 41), (true, 0x80, 0x14));
        assert_eq!(tx_power_register_fields(58), (false, 0x00, 0x1D));
    }

    #[test]
    fn normal_tx_and_software_ack_require_distinct_dma_storage() {
        let stride = DMA_BUF_LEN as u32;
        assert!(dma_buffer_layout_valid([
            0x1000,
            0x1000 + stride,
            0x1000 + 2 * stride,
            0x1000 + 3 * stride,
        ]));
        assert!(!dma_buffer_layout_valid([0x1000, 0x1090, 0x1120, 0x1120,]));
        assert!(!dma_buffer_layout_valid([0x1000, 0x1090, 0x1120, 0x1124,]));
    }

    #[test]
    fn ack_pending_table_matches_only_exact_data_request_source() {
        let mut table = AckPendingTable::new();
        let child = AckPendingAddress::Short {
            pan_id: 0x1234,
            address: 0x3344,
        };
        table.set(child, true).unwrap();

        let request = frame::data_request_associated_short(1, 0x1234, 0x0001, 0x3344);
        assert!(table.frame_pending(&request));

        let other = frame::data_request_associated_short(2, 0x1234, 0x0001, 0x3345);
        assert!(!table.frame_pending(&other));
        assert!(!table.frame_pending(&frame::data_frame_short(3, 0x1234, 0x0001, 0x3344)));

        table.set(child, false).unwrap();
        assert!(!table.frame_pending(&request));

        let extended_child = AckPendingAddress::Extended {
            pan_id: 0x1234,
            address: [1, 2, 3, 4, 5, 6, 7, 8],
        };
        table.set(extended_child, true).unwrap();
        let extended_request =
            frame::data_request_short(4, 0x1234, 0x0001, [1, 2, 3, 4, 5, 6, 7, 8]);
        assert!(table.frame_pending(&extended_request));
    }

    #[test]
    fn ack_path_lookup_matches_a_polling_association_candidate() {
        // An extended-source association poll, as an STM32WB55 sends it while
        // its Association Response is pending at this router.
        let mut table = AckPendingTable::new();
        let candidate = [0x6F, 0x5E, 0x4D, 0x3C, 0x26, 0xE1, 0x80, 0x00];
        table
            .set(
                AckPendingAddress::Short {
                    pan_id: 0x5A3C,
                    address: 0x1234,
                },
                true,
            )
            .unwrap();
        table
            .set(
                AckPendingAddress::Extended {
                    pan_id: 0x5A3C,
                    address: candidate,
                },
                true,
            )
            .unwrap();
        let mut poll = [0u8; 16];
        poll[..7].copy_from_slice(&[0x63, 0xC8, 0x2C, 0x3C, 0x5A, 0x06, 0x5C]);
        poll[7..15].copy_from_slice(&candidate);
        poll[15] = frame::CMD_ID_DATA_REQUEST;
        assert!(table.data_request_pending(&poll));
        assert!(table.frame_pending(&poll));

        // One differing address byte, another PAN, a secured frame and a
        // trailing byte all miss.
        let mut other = poll;
        other[14] ^= 1;
        assert!(!table.frame_pending(&other));
        let mut other_pan = poll;
        other_pan[3] = 0x00;
        assert!(!table.frame_pending(&other_pan));
        let mut secured = poll;
        secured[0] |= 1 << 3;
        assert!(!table.frame_pending(&secured));
        let mut longer = [0u8; 17];
        longer[..16].copy_from_slice(&poll);
        assert!(!table.frame_pending(&longer));
        // A short-source poll never matches an extended entry, nor the
        // reverse.
        let short_poll = frame::data_request_associated_short(5, 0x5A3C, 0x5C06, 0x1234);
        assert!(table.frame_pending(&short_poll));
        let short_miss = frame::data_request_associated_short(6, 0x5A3C, 0x5C06, 0x5E6F);
        assert!(!table.frame_pending(&short_miss));
    }

    #[test]
    fn ack_path_lookup_requires_pan_id_compression() {
        let mut table = AckPendingTable::new();
        table
            .set(
                AckPendingAddress::Short {
                    pan_id: 0x1234,
                    address: 0x3344,
                },
                true,
            )
            .unwrap();
        // Data Request with an explicit, equal source PAN: accepted by the
        // reference parser, deliberately not by the `.ram_code` lookup.
        let explicit = [
            0x23, 0x88, 0x01, 0x34, 0x12, 0x01, 0x00, 0x34, 0x12, 0x44, 0x33, 0x04,
        ];
        assert!(data_request_source(&explicit).is_some());
        assert!(!table.data_request_pending(&explicit));
        // Its ACK is always FP = 0 and it is never flagged as a poll the
        // table answered: arming cannot turn its next ACK into FP = 1, so a
        // flag would hold the child's frame for good.
        assert_eq!(table.poll_ack(&explicit), None);
    }

    /// The ACK path's decision for each Data Request is recorded with that
    /// frame: the secured-rejoin sequence of #23 on a TLSR8258 parent.
    #[test]
    fn ack_path_reports_each_polls_frame_pending_decision() {
        let mut table = AckPendingTable::new();
        let child = AckPendingAddress::Short {
            pan_id: 0x1A62,
            address: 0x3C5B,
        };
        let stale = frame::data_request_associated_short(0x10, 0x1A62, 0x0000, 0x3C5B);
        // Polled before the Rejoin Response was queued: FP = 0, recorded.
        assert_eq!(table.poll_ack(&stale), Some(false));
        table.set(child, true).unwrap();
        let next = frame::data_request_associated_short(0x11, 0x1A62, 0x0000, 0x3C5B);
        assert_eq!(table.poll_ack(&next), Some(true));
        // Another child's poll stays FP = 0; non-polls are not decisions.
        let other = frame::data_request_associated_short(0x12, 0x1A62, 0x0000, 0x3344);
        assert_eq!(table.poll_ack(&other), Some(false));
        assert_eq!(
            table.poll_ack(&frame::data_frame_short(0x13, 0x1A62, 0x0000, 0x3C5B)),
            None
        );
        let mut secured = next;
        secured[0] |= 1 << 3;
        assert_eq!(table.poll_ack(&secured), None);
        // Extended-source poll (association / rejoin candidate) unarmed.
        let candidate = frame::data_request_short(0x14, 0x1A62, 0x0000, [7; 8]);
        assert_eq!(table.poll_ack(&candidate), Some(false));
        // Disarmed after delivery: the next poll is FP = 0 again.
        table.set(child, false).unwrap();
        assert_eq!(table.poll_ack(&next), Some(false));
    }

    #[test]
    fn the_poll_flag_rides_in_the_length_byte_through_the_queue() {
        let poll = frame::data_request_associated_short(0x10, 0x1A62, 0x0000, 0x3C5B);
        let mut flagged = ReceivedFrame::new(&poll, 0xF0, -40);
        assert!(!flagged.acked_without_frame_pending());
        flagged.add_poll_flag(POLL_ACKED_WITHOUT_FRAME_PENDING);
        assert!(flagged.acked_without_frame_pending());
        assert_eq!(flagged.as_slice(), poll);
        assert_eq!(flagged.len(), poll.len());
        let mut longest = ReceivedFrame::new(&[0x41; MAX_MAC_FRAME_LEN], 0, 0);
        longest.add_poll_flag(POLL_ACKED_WITHOUT_FRAME_PENDING);
        assert_eq!(longest.len(), MAX_MAC_FRAME_LEN);
        assert!(!longest.is_empty());

        // Queued between other frames, evicted and reused slots: each frame
        // keeps its own flag (nothing per child, nothing per slot).
        let mut queue = RxQueue::new();
        let next = ReceivedFrame::new(
            &frame::data_request_associated_short(0x11, 0x1A62, 0x0000, 0x3C5B),
            0xF0,
            -40,
        );
        for _ in 0..IRQ_RX_QUEUE_CAPACITY / 2 {
            assert_eq!(queue.push(flagged, RxPriority::Local), RxQueuePush::Queued);
            assert_eq!(queue.push(next, RxPriority::Local), RxQueuePush::Queued);
        }
        for _ in 0..IRQ_RX_QUEUE_CAPACITY / 2 {
            let first = queue.pop().unwrap();
            assert!(first.acked_without_frame_pending() && first.as_slice()[2] == 0x10);
            let second = queue.pop().unwrap();
            assert!(!second.acked_without_frame_pending() && second.as_slice()[2] == 0x11);
        }
        // A full queue evicts a broadcast, never a poll's decision.
        let broadcast = ReceivedFrame::new(&frame::data_frame_short(1, 0x1A62, 0xFFFF, 1), 0, 0);
        assert_eq!(
            queue.push(broadcast, RxPriority::Broadcast),
            RxQueuePush::Queued
        );
        for _ in 1..IRQ_RX_QUEUE_CAPACITY {
            queue.push(next, RxPriority::Local);
        }
        assert_eq!(queue.push(flagged, RxPriority::Local), RxQueuePush::Evicted);
        for _ in 1..IRQ_RX_QUEUE_CAPACITY {
            assert!(!queue.pop().unwrap().acked_without_frame_pending());
        }
        assert!(queue.pop().unwrap().acked_without_frame_pending());
        assert!(queue.pop().is_none());
    }

    #[test]
    fn association_request_never_performs_a_frame_pending_match() {
        // Frame 3084 from the clean BL702 -> TLSR8258 parent capture. Unlike
        // an extended Data Request, an Association Request has source PAN
        // 0xffff and command ID 0x01.
        let association_request = [
            0x23, 0xC8, 0x9F, 0x3C, 0x5A, 0x1F, 0x6E, 0xFF, 0xFF, 0x7C, 0xB9, 0x4C, 0x0D, 0x0E,
            0x0F, 0x00, 0x00, 0x01, 0x80,
        ];
        assert_eq!(data_request_source(&association_request), None);

        let mut table = AckPendingTable::new();
        table
            .set(
                AckPendingAddress::Extended {
                    pan_id: 0x5A3C,
                    address: [0x7C, 0xB9, 0x4C, 0x0D, 0x0E, 0x0F, 0x00, 0x00],
                },
                true,
            )
            .unwrap();
        assert!(!table.frame_pending(&association_request));
    }

    #[test]
    fn ack_pending_table_is_bounded_and_validates_addresses() {
        let mut table = AckPendingTable::new();
        for address in 0..MAX_ACK_PENDING_ADDRESSES as u16 {
            table
                .set(
                    AckPendingAddress::Short {
                        pan_id: 0x1234,
                        address,
                    },
                    true,
                )
                .unwrap();
        }
        assert_eq!(
            table.set(
                AckPendingAddress::Short {
                    pan_id: 0x1234,
                    address: 0x0100,
                },
                true,
            ),
            Err(AckPendingError::TableFull)
        );
        assert_eq!(
            table.set(
                AckPendingAddress::Short {
                    pan_id: 0x1234,
                    address: 0xFFFF,
                },
                true,
            ),
            Err(AckPendingError::InvalidAddress)
        );
    }

    #[test]
    fn clearing_ack_pending_table_removes_all_child_state() {
        let mut table = AckPendingTable::new();
        let child = AckPendingAddress::Extended {
            pan_id: 0x1234,
            address: [1, 2, 3, 4, 5, 6, 7, 8],
        };
        let request = frame::data_request_short(1, 0x1234, 0x0001, [1, 2, 3, 4, 5, 6, 7, 8]);
        table.set(child, true).unwrap();
        assert!(table.frame_pending(&request));

        table.clear();

        assert!(!table.frame_pending(&request));
    }

    #[test]
    fn ack_pending_lookup_is_sorted_and_exact_at_capacity() {
        let mut table = AckPendingTable::new();
        for address in (0..MAX_ACK_PENDING_ADDRESSES as u16).rev() {
            table
                .set(
                    AckPendingAddress::Short {
                        pan_id: 0x1234,
                        address,
                    },
                    true,
                )
                .unwrap();
        }
        for address in 0..MAX_ACK_PENDING_ADDRESSES as u16 {
            assert!(table.frame_pending_for(AckPendingAddress::Short {
                pan_id: 0x1234,
                address,
            }));
            assert_eq!(
                table.entries[address as usize].address,
                AckPendingAddress::Short {
                    pan_id: 0x1234,
                    address,
                }
            );
        }
        assert!(!table.frame_pending_for(AckPendingAddress::Short {
            pan_id: 0x1234,
            address: 0x1234,
        }));
    }

    #[test]
    fn ack_settle_is_anchored_to_rx_completion_and_wrap_safe() {
        assert_eq!(remaining_settle_ticks(1_000, 1_030, 120), 90);
        assert_eq!(remaining_settle_ticks(1_000, 1_120, 120), 0);
        assert_eq!(remaining_settle_ticks(1_000, 1_200, 120), 0);
        assert_eq!(remaining_settle_ticks(u32::MAX - 9, 20, 120), 90);
    }

    #[test]
    fn ack_frame_pending_changes_only_the_pending_bit() {
        assert_eq!(ack_frame_control(false), 0x02);
        assert_eq!(ack_frame_control(true), 0x12);
    }

    /// Two buffers, a DMA pointer and an active index, as on the chip.
    #[derive(Default)]
    struct TwoBuffers {
        frames: [Option<u8>; 2],
        active: usize,
        dma: usize,
        complete: bool,
        read: [Option<u8>; 6],
        reads: usize,
    }

    impl TwoBuffers {
        fn arrive(&mut self, frame: u8) {
            self.frames[self.dma] = Some(frame);
            self.complete = true;
        }
    }

    impl BackoffReceiver for TwoBuffers {
        type Buffer = usize;

        fn finish_reception(&mut self) -> bool {
            let complete = core::mem::take(&mut self.complete);
            if complete {
                let frame = self.frames[self.active].take();
                self.read[self.reads] = frame;
                self.reads += 1;
                self.active ^= 1;
                self.dma = self.active;
            }
            complete
        }

        fn stop(&mut self) {
            self.complete = false;
        }

        fn active_buffer(&self) -> usize {
            self.active
        }

        fn receive_into(&mut self, buffer: usize) {
            self.dma = buffer;
        }
    }

    /// A frame completes as a backoff begins, and another arrives during it.
    #[test]
    fn a_backoff_receives_into_the_buffer_the_software_reads() {
        let mut receiver = TwoBuffers::default();
        for (at_entry, during_backoff) in [(1, 2), (3, 4), (5, 6)] {
            receiver.arrive(at_entry);
            restart_reception(&mut receiver);
            receiver.arrive(during_backoff);
            receiver.finish_reception();
        }
        assert_eq!(receiver.read, [1, 2, 3, 4, 5, 6].map(Some));
    }

    /// A frame on the air, times in microseconds.
    #[derive(Clone, Copy)]
    struct OnAir {
        start: u32,
        end: u32,
        /// Strong enough for the energy detection.
        loud: bool,
    }

    const fn quiet(start: u32, end: u32) -> OnAir {
        OnAir {
            start,
            end,
            loud: false,
        }
    }

    /// The radio among `air`, frames in the order of their times. Every look
    /// at the clock takes 8 us.
    struct FakeRadio<'a> {
        air: &'a [OnAir],
        time: core::cell::Cell<u32>,
        /// Frames of `air` that are over, received or missed.
        gone: usize,
        off: bool,
        /// Random numbers; the last one repeats.
        random: &'a [u32],
        assessed: usize,
        busy: usize,
        failures: usize,
        received: usize,
    }

    impl<'a> FakeRadio<'a> {
        fn new(air: &'a [OnAir], random: &'a [u32]) -> Self {
            Self {
                air,
                time: core::cell::Cell::new(0),
                gone: 0,
                off: true,
                random,
                assessed: 0,
                busy: 0,
                failures: 0,
                received: 0,
            }
        }

        fn current(&self) -> Option<OnAir> {
            let next = self.air.get(self.gone)?;
            (next.start <= self.time.get()).then_some(*next)
        }

        fn counts(&self) -> (usize, usize, usize) {
            (self.assessed, self.busy, self.failures)
        }
    }

    impl BackoffReceiver for FakeRadio<'_> {
        type Buffer = ();

        fn finish_reception(&mut self) -> bool {
            let Some(frame) = self.current() else {
                return false;
            };
            self.time.set(self.time.get().max(frame.end));
            self.take_completed()
        }

        fn stop(&mut self) {
            assert!(!self.receiving(), "a reception was cut off");
            self.off = true;
        }

        fn active_buffer(&self) {}

        fn receive_into(&mut self, (): ()) {
            self.off = false;
        }
    }

    impl CsmaRadio for FakeRadio<'_> {
        const SETTLE: u32 = 128;
        const SLOT: u32 = 320;
        const LONGEST_FRAME: u32 = 4_300;

        fn random(&mut self) -> u32 {
            let (first, rest) = self.random.split_first().unwrap();
            if !rest.is_empty() {
                self.random = rest;
            }
            *first
        }

        fn begin_backoff(&mut self, _backoffs: u8) {}

        fn now(&self) -> u32 {
            self.time.set(self.time.get() + 8);
            self.time.get()
        }

        fn take_completed(&mut self) -> bool {
            let done = self
                .current()
                .is_some_and(|frame| frame.end <= self.time.get());
            self.gone += usize::from(done);
            self.received += usize::from(done);
            done
        }

        fn receiving(&self) -> bool {
            self.current()
                .is_some_and(|frame| frame.end > self.time.get())
        }

        fn channel_is_clear(&mut self) -> bool {
            assert!(!self.off, "assessed with the receiver off");
            self.assessed += 1;
            let begun = self.time.get();
            self.time.set(begun + 128);
            !self
                .air
                .iter()
                .any(|frame| frame.loud && frame.start < begun + 128 && frame.end > begun)
        }

        fn count_busy(&mut self) {
            self.busy += 1;
        }

        fn count_failure(&mut self) {
            self.failures += 1;
        }
    }

    /// Only the assessment of the channel uses up an attempt.
    #[test]
    fn frames_in_the_backoff_cost_no_attempt() {
        // Seven periods end at 2,368 us. One frame ends before, two do.
        for air in [
            &[quiet(300, 1_300)][..],
            &[quiet(200, 700), quiet(900, 1_260)],
        ] {
            let mut radio = FakeRadio::new(air, &[7]);
            assert!(csma_ca(&mut radio, CsmaParams::DEFAULT));
            assert_eq!(radio.counts(), (1, 0, 0));
            assert_eq!(radio.received, air.len());
            assert!(radio.off);
            // The backoff has kept its end.
            let sent = radio.time.get();
            assert!((2_368..2_560).contains(&sent), "{sent}");
        }
    }

    /// The frame that is arriving when the backoff ends is let through, and so
    /// is its ACK, 192 us behind it. The channel is assessed after a new wait.
    #[test]
    fn a_frame_at_the_end_of_the_backoff_is_waited_for_with_its_ack() {
        let air = [quiet(2_000, 6_000), quiet(6_192, 6_544)];
        // Drawn behind the frame, and again behind the ACK if that is too soon.
        for (random, assessed) in [
            (&[7, 0, 0][..], 6_544 + 640),
            (&[7, 1, 5], 6_544 + 640 + 5 * 320),
            (&[7, 4], 6_000 + 640 + 4 * 320),
        ] {
            let mut radio = FakeRadio::new(&air, random);
            assert!(csma_ca(&mut radio, CsmaParams::DEFAULT));
            assert_eq!(radio.counts(), (1, 0, 0));
            assert_eq!(radio.received, 2);
            let sent = radio.time.get() - 128;
            assert!((assessed..assessed + 50).contains(&sent), "{sent}");
        }
    }

    /// Four routers whose backoffs end during the same frame: the first one to
    /// transmit is mostly alone. With a fixed wait behind the frame it never is.
    #[test]
    fn routers_that_waited_for_the_same_frame_do_not_transmit_together() {
        const ROUNDS: usize = 500;
        let air = [quiet(300, 3_700)];
        let mut state = 0x2545_F491u32;
        let mut random = || {
            state ^= state << 13;
            state ^= state >> 17;
            state ^= state << 5;
            state >> 8
        };
        let mut together = 0;
        for _ in 0..ROUNDS {
            let mut sent = [0; 4];
            for sent in &mut sent {
                // The first backoff ends during the frame.
                let numbers = [1 + random() % 7, random(), random(), random()];
                let mut radio = FakeRadio::new(&air, &numbers);
                radio.time.set(random() % 200);
                assert!(csma_ca(&mut radio, CsmaParams::DEFAULT));
                assert_eq!(radio.counts(), (1, 0, 0));
                *sent = radio.time.get();
            }
            sent.sort_unstable();
            // Closer than an assessment and a turnaround, neither hears the
            // other. Less 20 us: each looks at its clock at its own times.
            together += usize::from(sent[1] - sent[0] < 128 + 192 - 20);
        }
        // 1 - 4 * (0^3 + 1^3 + ... + 7^3) / 8^4 = 23 %.
        assert!(together < ROUNDS * 3 / 10, "{together} of {ROUNDS}");
    }

    /// A frame that begins while the channel is assessed makes the result
    /// old: that is a busy channel.
    #[test]
    fn a_frame_after_a_clear_channel_costs_one_busy_attempt() {
        let air = [quiet(180, 1_000)];
        let mut radio = FakeRadio::new(&air, &[0]);
        assert!(csma_ca(&mut radio, CsmaParams::DEFAULT));
        assert_eq!(radio.counts(), (2, 1, 0));
        assert_eq!(radio.received, 1);
        assert!(radio.off);
    }

    #[test]
    fn a_channel_that_stays_busy_ends_in_a_failure() {
        let noise = [OnAir {
            start: 0,
            end: u32::MAX,
            loud: true,
        }];
        let mut radio = FakeRadio::new(&noise, &[7]);
        // It is no frame that could be received.
        radio.gone = 1;
        assert!(!csma_ca(&mut radio, CsmaParams::DEFAULT));
        assert_eq!(radio.counts(), (5, 5, 1));
        assert!(radio.off);
    }

    /// Frames the energy detection does not see, without a gap to transmit in:
    /// every backoff ends all the same.
    #[test]
    fn frames_without_a_gap_do_not_hold_the_transmission_for_ever() {
        let mut air = [quiet(0, 0); 64];
        for (index, frame) in air.iter_mut().enumerate() {
            let start = index as u32 * 4_500;
            *frame = quiet(start, start + 4_250);
        }
        let mut radio = FakeRadio::new(&air, &[31]);
        let _ = csma_ca(&mut radio, CsmaParams::DEFAULT);
        // Each attempt: 31 periods and the 7 of a new wait, and at most three
        // frames that are let through, at its beginning, at its end and after
        // the assessment.
        let bound = 5 * (128 + (31 + 7) * 320 + 640 + 128 + 3 * 4_500);
        assert!(radio.time.get() < bound, "{}", radio.time.get());
        assert!(radio.off);
    }

    #[test]
    fn an_energy_piece_is_bounded_and_cuts_no_frame_off() {
        let over = |elapsed, receiving, received| {
            energy_piece_over(elapsed, 2_000, 4_300, receiving, received)
        };
        assert!(!over(1_999, false, false));
        assert!(over(2_000, false, false));
        // A frame at the end is let through, but not for ever.
        assert!(!over(2_000, true, false));
        assert!(!over(6_299, true, false));
        assert!(over(6_300, true, false));
        assert!(over(100, false, true));
    }

    /// A timer interrupt during an ACK wait enters the shared vector with the
    /// radio's own sources masked; the frame must stay with the ACK wait.
    #[test]
    fn a_foreign_interrupt_leaves_reception_to_the_synchronous_operation() {
        use crate::irq::IrqSource;
        let radio = IrqSource::Dma.mask() | IrqSource::ZbRt.mask();
        let timer = IrqSource::Timer1.mask();
        assert!(irq_owns_rx(radio, radio));
        assert!(irq_owns_rx(radio | timer, radio));
        assert!(!irq_owns_rx(timer, radio));
        assert!(!irq_owns_rx(0, radio));
    }

    #[test]
    fn router_restores_rx_after_every_bounded_operation_exit() {
        for _exit in [
            "receive timeout",
            "receive callback",
            "tx complete",
            "tx timeout",
            "cca failure",
        ] {
            assert_eq!(idle_rx_state(true), IdleRxState::Armed);
        }
    }

    #[test]
    fn sleepy_device_preserves_bounded_rx_windows() {
        assert_eq!(idle_rx_state(false), IdleRxState::Off);
    }

    const TEST_FILTER: RxAddressFilter = RxAddressFilter {
        pan_id: 0x1A62,
        short_address: 0x9F3C,
        extended_address: [0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88],
        enabled: true,
    };

    /// MAC header: Frame Control, sequence number, destination PAN,
    /// destination short address, then two payload bytes. Data frame with
    /// short destination and short source addressing.
    fn short_data_to(pan: u16, destination: u16) -> [u8; 9] {
        let pan = pan.to_le_bytes();
        let destination = destination.to_le_bytes();
        [
            0x61,
            0x88,
            0x42,
            pan[0],
            pan[1],
            destination[0],
            destination[1],
            0xAA,
            0xBB,
        ]
    }

    /// Same, with extended destination addressing (dst addr mode 0b11).
    fn extended_data_to(pan: u16, destination: [u8; 8]) -> [u8; 15] {
        let pan = pan.to_le_bytes();
        let mut psdu = [0u8; 15];
        psdu[..3].copy_from_slice(&[0x61, 0x8C, 0x43]);
        psdu[3..5].copy_from_slice(&pan);
        psdu[5..13].copy_from_slice(&destination);
        psdu[13..].copy_from_slice(&[0xAA, 0xBB]);
        psdu
    }

    fn frame_with_priority(priority: RxPriority, tag: u8) -> (ReceivedFrame, RxPriority) {
        (ReceivedFrame::new(&[tag; 5], 0xFF, -40), priority)
    }

    /// Drain the queue into a fixed buffer of first payload bytes.
    fn drain_tags(queue: &mut RxQueue) -> ([u8; IRQ_RX_QUEUE_CAPACITY], usize) {
        let mut tags = [0u8; IRQ_RX_QUEUE_CAPACITY];
        let mut count = 0;
        while let Some(frame) = queue.pop() {
            tags[count] = frame.as_slice()[0];
            count += 1;
        }
        (tags, count)
    }

    #[test]
    fn priority_classifier_matches_short_extended_and_broadcast_modes() {
        // Unicast to our short address inside our PAN.
        assert_eq!(
            classify_rx_priority(&short_data_to(0x1A62, 0x9F3C), &TEST_FILTER),
            RxPriority::Local
        );
        // Unicast to our extended address inside our PAN.
        assert_eq!(
            classify_rx_priority(
                &extended_data_to(0x1A62, TEST_FILTER.extended_address),
                &TEST_FILTER
            ),
            RxPriority::Local
        );
        // MAC broadcast inside our PAN.
        assert_eq!(
            classify_rx_priority(&short_data_to(0x1A62, 0xFFFF), &TEST_FILTER),
            RxPriority::Broadcast
        );
        // Broadcast PAN (a Beacon Request's addressing) is not foreign.
        assert_eq!(
            classify_rx_priority(&short_data_to(0xFFFF, 0xFFFF), &TEST_FILTER),
            RxPriority::Broadcast
        );
        // Beacon: no destination addressing at all, short source only.
        assert_eq!(
            classify_rx_priority(&[0x00, 0x80, 0x01, 0x62, 0x1A, 0x00, 0x00], &TEST_FILTER),
            RxPriority::Broadcast
        );
        // Acknowledgement, which carries no addressing fields at all.
        assert_eq!(
            classify_rx_priority(&[0x02, 0x00, 0x61], &TEST_FILTER),
            RxPriority::Ack
        );
        assert_eq!(
            classify_rx_priority(&[ack_frame_control(true), 0x00, 0x61], &TEST_FILTER),
            RxPriority::Ack
        );
    }

    #[test]
    fn priority_classifier_rejects_other_pans_and_other_nodes() {
        // Same PAN, some other node's short address.
        assert_eq!(
            classify_rx_priority(&short_data_to(0x1A62, 0x1234), &TEST_FILTER),
            RxPriority::Foreign
        );
        // Another PAN entirely: exactly the traffic that filled the queue.
        assert_eq!(
            classify_rx_priority(&short_data_to(0x7788, 0x9F3C), &TEST_FILTER),
            RxPriority::Foreign
        );
        // Same PAN, some other node's extended address.
        assert_eq!(
            classify_rx_priority(&extended_data_to(0x1A62, [0xFE; 8]), &TEST_FILTER),
            RxPriority::Foreign
        );
    }

    #[test]
    fn priority_classifier_handles_malformed_frames_without_panicking() {
        // Shorter than Frame Control + sequence number.
        assert_eq!(classify_rx_priority(&[], &TEST_FILTER), RxPriority::Foreign);
        assert_eq!(
            classify_rx_priority(&[0x61], &TEST_FILTER),
            RxPriority::Foreign
        );
        assert_eq!(
            classify_rx_priority(&[0x61, 0x88], &TEST_FILTER),
            RxPriority::Foreign
        );
        // Short destination addressing claimed but truncated.
        assert_eq!(
            classify_rx_priority(&[0x61, 0x88, 0x42, 0x62, 0x1A], &TEST_FILTER),
            RxPriority::Foreign
        );
        // Extended destination addressing claimed but truncated.
        assert_eq!(
            classify_rx_priority(&[0x61, 0x8C, 0x42, 0x62, 0x1A, 0x11, 0x22], &TEST_FILTER),
            RxPriority::Foreign
        );
        // Reserved destination addressing mode 0b01.
        assert_eq!(
            classify_rx_priority(&[0x61, 0x84, 0x42, 0x62, 0x1A, 0xAA, 0xBB], &TEST_FILTER),
            RxPriority::Foreign
        );
        // Reserved frame type 0b101.
        assert_eq!(
            classify_rx_priority(&[0x65, 0x88, 0x42, 0x62, 0x1A, 0x3C, 0x9F], &TEST_FILTER),
            RxPriority::Foreign
        );
        // Neither source nor destination addressing, and not an ACK.
        assert_eq!(
            classify_rx_priority(&[0x01, 0x00, 0x42], &TEST_FILTER),
            RxPriority::Foreign
        );
    }

    #[test]
    fn priority_classifier_stays_neutral_before_the_local_identity_is_known() {
        // Before `set_ack_filter`, and during scan/association when the PAN
        // id is still 0xFFFF, nothing can be proven foreign, so every frame
        // must classify identically and the queue must behave as pure FIFO.
        let disabled = RxAddressFilter {
            enabled: false,
            ..TEST_FILTER
        };
        let unassociated = RxAddressFilter {
            pan_id: 0xFFFF,
            short_address: 0xFFFF,
            ..TEST_FILTER
        };
        for filter in [disabled, unassociated] {
            assert_eq!(
                classify_rx_priority(&short_data_to(0x7788, 0x1234), &filter),
                RxPriority::Local
            );
            assert_eq!(
                classify_rx_priority(&short_data_to(0x1A62, 0xFFFF), &filter),
                RxPriority::Local
            );
            // Before the local identity is known even an ACK cannot be
            // attributed safely, so all valid frames share one FIFO class.
            assert_eq!(
                classify_rx_priority(&[0x02, 0x00, 0x61], &filter),
                RxPriority::Local
            );
        }
    }

    #[test]
    fn priority_classifier_ignores_an_unassigned_short_address() {
        // 0xFFF8..=0xFFFF are not assignable short addresses. A frame to
        // 0xFFFE must never be mistaken for a frame to an unjoined node.
        let unassigned = RxAddressFilter {
            short_address: 0xFFFE,
            ..TEST_FILTER
        };
        assert_eq!(
            classify_rx_priority(&short_data_to(0x1A62, 0xFFFE), &unassigned),
            RxPriority::Foreign
        );
        // The extended address still identifies us before a short address
        // is assigned, which is how an Association Response arrives.
        assert_eq!(
            classify_rx_priority(
                &extended_data_to(0x1A62, TEST_FILTER.extended_address),
                &unassigned
            ),
            RxPriority::Local
        );
    }

    fn admitted(psdu: &[u8], filter: &RxAddressFilter) -> bool {
        rx_queue_admits(classify_rx_priority(psdu, filter))
    }

    #[test]
    fn rx_queue_admits_only_frames_a_consumer_can_use() {
        // Addressed to us, MAC broadcasts and beacons take a slot.
        assert!(admitted(&short_data_to(0x1A62, 0x9F3C), &TEST_FILTER));
        assert!(admitted(
            &extended_data_to(0x1A62, TEST_FILTER.extended_address),
            &TEST_FILTER
        ));
        assert!(admitted(&short_data_to(0x1A62, 0xFFFF), &TEST_FILTER));
        assert!(admitted(&short_data_to(0xFFFF, 0xFFFF), &TEST_FILTER));
        assert!(admitted(
            &[0x00, 0x80, 0x01, 0x62, 0x1A, 0x00, 0x00],
            &TEST_FILTER
        ));
        // Other nodes' unicasts, other PANs and stray ACKs never do: the MAC
        // would discard them, and they are what overflowed the queue.
        assert!(!admitted(&short_data_to(0x1A62, 0x1234), &TEST_FILTER));
        assert!(!admitted(&short_data_to(0x7788, 0x9F3C), &TEST_FILTER));
        assert!(!admitted(
            &extended_data_to(0x1A62, [0xFE; 8]),
            &TEST_FILTER
        ));
        assert!(!admitted(&[0x02, 0x00, 0x61], &TEST_FILTER));
        assert!(!admitted(
            &[ack_frame_control(true), 0x00, 0x61],
            &TEST_FILTER
        ));
        // Malformed headers are never admitted.
        assert!(!admitted(&[0x61, 0x88], &TEST_FILTER));
        assert!(!admitted(
            &[0x65, 0x88, 0x42, 0x62, 0x1A, 0x3C, 0x9F],
            &TEST_FILTER
        ));
    }

    #[test]
    fn promiscuous_or_unknown_identity_admits_every_well_formed_frame() {
        // `push_irq_rx` passes `enabled: false` while promiscuous (scan or
        // MacPromiscuousMode) and before `set_ack_filter`; an unassociated
        // node still has PAN id 0xFFFF.
        let promiscuous = RxAddressFilter {
            enabled: false,
            ..TEST_FILTER
        };
        let unassociated = RxAddressFilter {
            pan_id: 0xFFFF,
            short_address: 0xFFFF,
            ..TEST_FILTER
        };
        for filter in [promiscuous, unassociated] {
            assert!(admitted(&short_data_to(0x7788, 0x1234), &filter));
            assert!(admitted(&short_data_to(0x1A62, 0x1234), &filter));
            assert!(admitted(&extended_data_to(0x1A62, [0xFE; 8]), &filter));
            assert!(admitted(&[0x02, 0x00, 0x61], &filter));
            assert!(admitted(
                &[0x00, 0x80, 0x01, 0x62, 0x1A, 0x00, 0x00],
                &filter
            ));
            assert!(!admitted(&[0x61, 0x88], &filter));
        }
    }

    #[test]
    fn zero_initialised_rx_queue_matches_a_fifo_model_under_eviction() {
        // `RxQueue::new()` is all-zero (so the static lands in `.bss`); the
        // XOR-encoded `order` must decode to a valid permutation and keep
        // exact FIFO-with-priority-eviction semantics through every wrap.
        let mut queue = RxQueue::new();
        assert!(queue.order.iter().all(|&entry| entry == 0));
        let mut model: [(u8, RxPriority); 64] = [(0, RxPriority::Foreign); 64];
        let mut model_len = 0usize;
        let mut random = 0x1234_5678u32;
        let mut tag = 0u8;
        for _ in 0..20_000 {
            random ^= random << 13;
            random ^= random >> 17;
            random ^= random << 5;
            if random.is_multiple_of(3) {
                let popped = queue.pop().map(|frame| frame.as_slice()[0]);
                let expected = (model_len != 0).then(|| {
                    let front = model[0].0;
                    model.copy_within(1..model_len, 0);
                    model_len -= 1;
                    front
                });
                assert_eq!(popped, expected);
            } else {
                let priority = match (random >> 8) % 4 {
                    0 => RxPriority::Foreign,
                    1 => RxPriority::Ack,
                    2 => RxPriority::Broadcast,
                    _ => RxPriority::Local,
                };
                tag = tag.wrapping_add(1);
                let outcome = queue.push(ReceivedFrame::new(&[tag; 3], 0, 0), priority);
                if model_len < IRQ_RX_QUEUE_CAPACITY {
                    assert_eq!(outcome, RxQueuePush::Queued);
                    model[model_len] = (tag, priority);
                    model_len += 1;
                } else {
                    let lowest = model[..model_len]
                        .iter()
                        .map(|entry| entry.1)
                        .min()
                        .unwrap();
                    if lowest < priority {
                        assert_eq!(outcome, RxQueuePush::Evicted);
                        let victim = model[..model_len]
                            .iter()
                            .position(|entry| entry.1 == lowest)
                            .unwrap();
                        model.copy_within(victim + 1..model_len, victim);
                        model[model_len - 1] = (tag, priority);
                    } else {
                        assert_eq!(outcome, RxQueuePush::Dropped);
                    }
                }
            }
            assert_eq!(queue.len(), model_len);
            let mut seen = [false; IRQ_RX_QUEUE_CAPACITY];
            for index in 0..IRQ_RX_QUEUE_CAPACITY {
                let slot = queue.order_get(index) as usize;
                assert!(!seen[slot], "order must stay a permutation");
                seen[slot] = true;
            }
        }
    }

    #[test]
    fn rx_queue_is_strict_fifo_while_it_has_room() {
        let mut queue = RxQueue::new();
        for tag in 0..IRQ_RX_QUEUE_CAPACITY as u8 {
            let (frame, priority) = frame_with_priority(RxPriority::Foreign, tag);
            assert_eq!(queue.push(frame, priority), RxQueuePush::Queued);
        }
        assert_eq!(queue.len(), IRQ_RX_QUEUE_CAPACITY);
        for tag in 0..IRQ_RX_QUEUE_CAPACITY as u8 {
            assert_eq!(queue.pop().unwrap().as_slice(), [tag; 5]);
        }
        assert!(queue.pop().is_none());
        // Nothing was lost, so neither counter moved.
        assert_eq!(
            queue.counters(),
            (0, 0, IRQ_RX_QUEUE_CAPACITY as u8),
            "an un-overflowed queue must not report any loss"
        );
    }

    #[test]
    fn rx_queue_wraps_without_reordering_or_losing_frames() {
        let mut queue = RxQueue::new();
        let mut expected = 0u8;
        for tag in 0..(3 * IRQ_RX_QUEUE_CAPACITY) as u8 {
            let (frame, priority) = frame_with_priority(RxPriority::Local, tag);
            assert_eq!(queue.push(frame, priority), RxQueuePush::Queued);
            if queue.len() == 4 {
                for _ in 0..4 {
                    assert_eq!(queue.pop().unwrap().as_slice(), [expected; 5]);
                    expected += 1;
                }
            }
        }
        assert_eq!(queue.counters().0, 0);
        assert_eq!(queue.counters().1, 0);
    }

    #[test]
    fn overloaded_rx_queue_keeps_a_new_local_frame_over_stale_foreign_traffic() {
        let mut queue = RxQueue::new();
        for tag in 0..IRQ_RX_QUEUE_CAPACITY as u8 {
            let (frame, priority) = frame_with_priority(RxPriority::Foreign, tag);
            queue.push(frame, priority);
        }
        // The ZDO response the coordinator sent 45 ms after our request.
        let (response, priority) = frame_with_priority(RxPriority::Local, 0xC1);
        assert_eq!(queue.push(response, priority), RxQueuePush::Evicted);

        // The oldest unrelated frame is the one that was sacrificed, and the
        // surviving foreign frames keep their relative order.
        for tag in 1..IRQ_RX_QUEUE_CAPACITY as u8 {
            assert_eq!(queue.pop().unwrap().as_slice(), [tag; 5]);
        }
        assert_eq!(queue.pop().unwrap().as_slice(), [0xC1; 5]);
        assert!(queue.pop().is_none());
        assert_eq!(queue.counters().0, 1, "one frame was lost overall");
        assert_eq!(queue.counters().1, 1, "and it was lost by eviction");
    }

    #[test]
    fn overloaded_rx_queue_keeps_a_new_ack_over_stale_foreign_traffic() {
        let mut queue = RxQueue::new();
        for tag in 0..IRQ_RX_QUEUE_CAPACITY as u8 {
            let (frame, priority) = frame_with_priority(RxPriority::Foreign, tag);
            queue.push(frame, priority);
        }
        let (ack, priority) = frame_with_priority(RxPriority::Ack, 0xAC);
        assert_eq!(queue.push(ack, priority), RxQueuePush::Evicted);
        let (tags, count) = drain_tags(&mut queue);
        let tags = &tags[..count];
        assert!(tags.contains(&0xAC), "the ACK must survive: {tags:?}");
        assert!(
            !tags.contains(&0),
            "the oldest foreign frame must be evicted"
        );
    }

    #[test]
    fn overloaded_rx_queue_keeps_local_data_over_queued_acks() {
        let mut queue = RxQueue::new();
        for tag in 0..IRQ_RX_QUEUE_CAPACITY as u8 {
            let (frame, priority) = frame_with_priority(RxPriority::Ack, tag);
            queue.push(frame, priority);
        }
        let (response, priority) = frame_with_priority(RxPriority::Local, 0xC1);
        assert_eq!(queue.push(response, priority), RxQueuePush::Evicted);
        let (tags, count) = drain_tags(&mut queue);
        let tags = &tags[..count];
        assert!(
            tags.contains(&0xC1),
            "a local ZDO response must survive queued foreign ACKs: {tags:?}"
        );
        assert!(!tags.contains(&0), "the oldest queued ACK must be evicted");
    }

    #[test]
    fn overloaded_rx_queue_never_evicts_an_equally_important_frame() {
        let mut queue = RxQueue::new();
        for tag in 0..IRQ_RX_QUEUE_CAPACITY as u8 {
            let (frame, priority) = frame_with_priority(RxPriority::Local, tag);
            queue.push(frame, priority);
        }
        // Nothing queued is less important, so the arrival is dropped and
        // the established FIFO order is preserved intact.
        let (late, priority) = frame_with_priority(RxPriority::Local, 0xEE);
        assert_eq!(queue.push(late, priority), RxQueuePush::Dropped);
        // A foreign arrival is likewise dropped, not allowed to displace
        // anything.
        let (foreign, priority) = frame_with_priority(RxPriority::Foreign, 0xFA);
        assert_eq!(queue.push(foreign, priority), RxQueuePush::Dropped);
        for tag in 0..IRQ_RX_QUEUE_CAPACITY as u8 {
            assert_eq!(queue.pop().unwrap().as_slice(), [tag; 5]);
        }
        assert!(queue.pop().is_none());
        assert_eq!(queue.counters().0, 2, "both arrivals count as loss");
        assert_eq!(queue.counters().1, 0, "neither was an eviction");
    }

    #[test]
    fn rx_queue_evicts_the_oldest_lowest_priority_entry_only() {
        let mut queue = RxQueue::new();
        // Alternate foreign and local so eviction has a real choice.
        for tag in 0..IRQ_RX_QUEUE_CAPACITY as u8 {
            let priority = if tag % 2 == 0 {
                RxPriority::Local
            } else {
                RxPriority::Foreign
            };
            let (frame, priority) = frame_with_priority(priority, tag);
            queue.push(frame, priority);
        }
        let (local, priority) = frame_with_priority(RxPriority::Local, 0xAC);
        assert_eq!(queue.push(local, priority), RxQueuePush::Evicted);
        let (tags, count) = drain_tags(&mut queue);
        let tags = &tags[..count];
        // Tag 1 was the oldest foreign entry; every local entry survived.
        assert!(!tags.contains(&1), "{tags:?}");
        for local in (0..IRQ_RX_QUEUE_CAPACITY as u8).step_by(2) {
            assert!(tags.contains(&local), "{tags:?}");
        }
        assert_eq!(tags.last(), Some(&0xAC));
    }

    #[test]
    fn would_drop_predicts_an_outright_drop_exactly() {
        let mut queue = RxQueue::new();
        // Not full: nothing is dropped.
        for tag in 0..(IRQ_RX_QUEUE_CAPACITY - 1) as u8 {
            let (frame, priority) = frame_with_priority(RxPriority::Local, tag);
            queue.push(frame, priority);
        }
        assert!(!queue.would_drop(RxPriority::Local));
        // Full with one broadcast: a local arrival evicts it.
        let (frame, priority) = frame_with_priority(RxPriority::Broadcast, 0xB0);
        queue.push(frame, priority);
        assert!(!queue.would_drop(RxPriority::Local));
        assert!(queue.would_drop(RxPriority::Broadcast));
        let (frame, priority) = frame_with_priority(RxPriority::Local, 0xA0);
        assert_eq!(queue.push(frame, priority), RxQueuePush::Evicted);
        // Full of local frames: the next local arrival is dropped.
        assert!(queue.would_drop(RxPriority::Local));
        let (frame, priority) = frame_with_priority(RxPriority::Local, 0xA1);
        assert_eq!(queue.push(frame, priority), RxQueuePush::Dropped);
        // One pop makes room again.
        queue.pop();
        assert!(!queue.would_drop(RxPriority::Local));
    }

    #[test]
    fn rx_queue_counters_are_cumulative_and_high_water_is_measured() {
        let mut queue = RxQueue::new();
        assert_eq!(queue.counters(), (0, 0, 0));
        for tag in 0..4u8 {
            let (frame, priority) = frame_with_priority(RxPriority::Foreign, tag);
            queue.push(frame, priority);
        }
        assert_eq!(queue.counters(), (0, 0, 4));
        for _ in 0..4 {
            queue.pop();
        }
        // Draining must not walk the high-water mark back.
        assert_eq!(queue.counters(), (0, 0, 4));
        // `clear()` (retention sleep) also keeps the cumulative history: a
        // reliability defect has to stay attributable across sleep cycles.
        queue.clear();
        assert_eq!(queue.counters(), (0, 0, 4));
    }
}

#[cfg(target_arch = "tc32")]
mod hw {
    use core::sync::atomic::{Ordering, compiler_fence};

    use super::frame::{self, BeaconInfo};
    use super::{
        AckPendingAddress, AckPendingError, AckPendingTable, CsmaParams, DMA_BUF_LEN, DmaBuf,
        MAX_MAC_FRAME_LEN, RawRxOutcome, ReceivedFrame, RxAddressFilter, RxPriority, RxQueue,
        RxQueuePush, phy,
    };
    use crate::timer;

    #[unsafe(link_section = ".rf_dma")]
    static mut RF_RX_BUF: [DmaBuf; 2] = [DmaBuf([0u8; DMA_BUF_LEN]), DmaBuf([0u8; DMA_BUF_LEN])];
    #[unsafe(link_section = ".rf_dma")]
    static mut RF_TX_BUF: DmaBuf = DmaBuf([0u8; DMA_BUF_LEN]);
    /// Turnaround-critical software ACK storage. This must not alias
    /// `RF_TX_BUF`: synchronous TX can service a completed RX before it
    /// triggers DMA for the caller's already-encoded frame.
    #[unsafe(link_section = ".rf_dma")]
    static mut RF_ACK_TX_BUF: DmaBuf = DmaBuf([0u8; DMA_BUF_LEN]);

    #[repr(C)]
    #[derive(Clone, Copy)]
    struct AckFilter {
        pan_id: u16,
        short_address: u16,
        extended_address: [u8; 8],
        enabled: u8,
        /// Non-zero: queue every well-formed frame (MAC promiscuous mode or
        /// a scan). The software-ACK identity above is unaffected. Fits the
        /// struct's existing tail padding.
        promiscuous: u8,
    }

    static mut ACK_FILTER: AckFilter = AckFilter {
        pan_id: 0xFFFF,
        short_address: 0xFFFF,
        extended_address: [0; 8],
        enabled: 0,
        promiscuous: 0,
    };
    // Updates are published by flipping ACK_PENDING_ACTIVE only after the
    // inactive snapshot is complete. This keeps an eventual RX IRQ (and the
    // current polled turnaround path) from observing a half-shifted sorted
    // table while NWK changes one child's indirect state.
    static mut ACK_PENDING_TABLES: [AckPendingTable; 2] =
        [AckPendingTable::new(), AckPendingTable::new()];
    static mut ACK_PENDING_ACTIVE: u8 = 0;
    static mut SOFTWARE_ACK_COUNT: u32 = 0;
    static mut SOFTWARE_ACK_TIMEOUT_COUNT: u32 = 0;
    static mut SOFTWARE_ACK_WITHHELD_COUNT: u32 = 0;
    /// Set once by a parent ([`record_poll_acks`]); never written in an end
    /// device image, so there the poll check below folds away.
    static mut POLL_ACK_RECORD: bool = false;
    static mut ACTIVE_RX_INDEX: u8 = 0;
    static mut RX_ARMED_AFTER_TX: u8 = 0;
    static mut RX_ON_WHEN_IDLE: u8 = 0;
    static mut RX_ARMED: u8 = 0;
    static mut CSMA_RNG_STATE: u32 = 0;
    static mut CCA_ATTEMPT_COUNT: u32 = 0;
    static mut CCA_BUSY_COUNT: u32 = 0;
    static mut CHANNEL_ACCESS_FAILURE_COUNT: u32 = 0;
    static mut IRQ_RX_QUEUE: RxQueue = RxQueue::new(); // Receive-path diagnostics. Written only from the RX servicing paths
    // that already run, read only by `rx_diagnostics()`. Nothing in the
    // driver branches on them, so they cannot change radio behavior; the
    // only cost is one load/store per already-completed frame, all of it
    // outside the RX->ACK turnaround window.
    static mut RX_VALID_FRAME_COUNT: u32 = 0;
    static mut RX_INVALID_LENGTH_COUNT: u32 = 0;
    static mut RX_INVALID_CRC_COUNT: u32 = 0;
    static mut RX_DMA_INCOMPLETE_COUNT: u32 = 0;
    static mut RX_SERVICED_IRQ_COUNT: u32 = 0;
    static mut RX_SERVICED_POLLED_COUNT: u32 = 0;

    /// The two `reg_irq_mask`/`reg_irq_src` bits this module's RX path
    /// gates as a single unit: [`crate::irq::IrqSource::Dma`] (bit 4, the
    /// DMA-complete signal the RF RX DMA channel raises) and
    /// [`crate::irq::IrqSource::ZbRt`] (bit 13, the baseband "done" IRQ).
    /// Built from `crate::irq`'s canonical bit table instead of repeating
    /// the `(1 << 4) | (1 << 13)` literal here — see
    /// `mask_cpu_rx_irq`/`enable_cpu_rx_irq` below for why the
    /// mask/enable *control flow* itself still doesn't call through
    /// `crate::irq`'s `set_enabled`/`enable`/`disable`.
    const CPU_RX_IRQ_MASK: u32 =
        crate::irq::IrqSource::Dma.mask() | crate::irq::IrqSource::ZbRt.mask();

    const CCA_THRESHOLD_DBM: i8 = -70;
    /// RX-completion anchor to software-ACK `tx_pkt`.
    ///
    /// IEEE 802.15.4 starts an Imm-Ack aTurnaroundTime (12 symbols, 192 us)
    /// after the last symbol of the acknowledged frame. With the previous
    /// 120 us (the TLSR8258's minimum RX->TX settle) the SHR started about
    /// 143 us after the frame on air, against 190-199 us for the other
    /// routers on the same network. 160 us puts it about 185 us after the
    /// frame: still early enough for an STM32WB55 (CPU2 MAC), which kept
    /// ACKs at up to 199 us and discarded every one from 216 us on.
    const ACK_TURNAROUND_TICKS: u32 = timer::us(160);
    /// Longest 802.15.4 PPDU on air (6 B SHR/PHR + 127 B PSDU at 32 us/B),
    /// rounded up.
    const RX_MAX_PPDU_TICKS: u32 = timer::us(4_300);
    const CCA_RX_SETTLE_TICKS: u32 = timer::TICKS_PER_MS * 128 / 1_000;
    const CCA_SAMPLE_TICKS: u32 = timer::TICKS_PER_MS * 128 / 1_000;
    /// Longest uninterrupted energy measurement. With the receiver's settling
    /// and a frame let through at its end it takes less than 7 ms.
    const ENERGY_PIECE_TICKS: u32 = timer::us(2_000);
    const UNIT_BACKOFF_TICKS: u32 = timer::TICKS_PER_MS * 320 / 1_000;
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub enum TxOutcome {
        Sent,
        InvalidFrame,
        ChannelAccessFailure,
        Timeout,
    }

    #[derive(Debug, Clone, Copy)]
    pub struct CsmaStats {
        pub cca_attempts: u32,
        pub cca_busy: u32,
        pub channel_access_failures: u32,
    }

    /// Compile-time-ish alignment/placement facts the post-link script
    /// re-verifies from the linked ELF (see `verify_layout` in
    /// `scripts/tlsr8258.sh`): all DMA buffers must be 4-byte aligned,
    /// non-overlapping, and must live inside the `.rf_dma` section, i.e.
    /// outside the I-cache tag/data reservation.
    pub fn dma_buffers_aligned() -> bool {
        let rx0 = rx_buffer_ptr(0) as u32;
        let rx1 = rx_buffer_ptr(1) as u32;
        let tx = core::ptr::addr_of!(RF_TX_BUF) as u32;
        let ack_tx = core::ptr::addr_of!(RF_ACK_TX_BUF) as u32;
        super::dma_buffer_layout_valid([rx0, rx1, tx, ack_tx])
    }

    /// Bring up Timer0 + the RF PHY/DMA, and program channel 11 as the
    /// initial channel. Must run once, after `.data`/`.bss` init.
    pub fn init() {
        crate::mmio::disable_all_irqs();
        timer::init();
        set_active_rx_index(0);
        set_rx_armed(false);
        set_rx_armed_after_tx(false);
        set_rx_on_when_idle_flag(false);
        clear_irq_rx_queue();
        let rx_ptr = active_rx_ptr();
        phy::init(rx_ptr);
    }

    pub fn prepare_for_sleep() {
        mask_cpu_rx_irq();
        set_rx_on_when_idle_flag(false);
        phy::set_trx_off();
        set_rx_armed(false);
        phy::clear_irq_mask();
        phy::clear_irq_status();
    }

    pub fn set_channel(channel: u8) {
        let restore_rx = begin_radio_operation();
        phy::set_channel(channel);
        set_rx_armed(false);
        end_radio_operation(restore_rx);
    }

    /// Program the identity the software-ACK path acknowledges for, and
    /// leave promiscuous reception: the interrupt receive queue again admits
    /// only frames that can be addressed to this node (see
    /// [`super::rx_queue_admits`]).
    pub fn set_ack_filter(pan_id: u16, short_address: u16, extended_address: [u8; 8]) {
        let restore_irq = mask_cpu_rx_irq();
        unsafe {
            core::ptr::write_volatile(
                core::ptr::addr_of_mut!(ACK_FILTER),
                AckFilter {
                    pan_id,
                    short_address,
                    extended_address,
                    enabled: 1,
                    promiscuous: 0,
                },
            );
        }
        restore_cpu_rx_irq(restore_irq);
    }

    /// Queue every well-formed received frame regardless of its destination
    /// (MAC promiscuous mode, scans), keeping the software-ACK identity
    /// programmed by [`set_ack_filter`]. [`set_ack_filter`] ends it.
    pub fn set_rx_promiscuous() {
        let restore_irq = mask_cpu_rx_irq();
        unsafe {
            core::ptr::write_volatile(core::ptr::addr_of_mut!(ACK_FILTER.promiscuous), 1);
        }
        restore_cpu_rx_irq(restore_irq);
    }

    pub fn set_rx_on_when_idle(enabled: bool) {
        mask_cpu_rx_irq();
        set_rx_on_when_idle_flag(enabled);
        if enabled {
            if phy::rx_done() {
                queue_completed_rx_masked();
            }
            if !rx_is_armed() {
                rearm_rx(active_rx_ptr());
            }
            enable_cpu_rx_irq();
        } else {
            phy::set_trx_off();
            set_rx_armed(false);
            phy::rx_done_clear();
        }
    }

    pub fn set_ack_frame_pending(
        child: AckPendingAddress,
        pending: bool,
    ) -> Result<(), AckPendingError> {
        unsafe {
            let active =
                core::ptr::read_volatile(core::ptr::addr_of!(ACK_PENDING_ACTIVE)) as usize & 1;
            let next = active ^ 1;
            let tables = core::ptr::addr_of_mut!(ACK_PENDING_TABLES).cast::<AckPendingTable>();
            let mut table = core::ptr::read_volatile(tables.add(active));
            table.set(child, pending)?;
            core::ptr::write_volatile(tables.add(next), table);
            compiler_fence(Ordering::Release);
            core::ptr::write_volatile(core::ptr::addr_of_mut!(ACK_PENDING_ACTIVE), next as u8);
        }
        Ok(())
    }

    pub fn record_poll_acks() {
        // SAFETY: a single byte written once, before the parent receives;
        // the ACK path only reads it.
        unsafe { core::ptr::addr_of_mut!(POLL_ACK_RECORD).write(true) };
    }

    /// Plain (non-volatile) read: an image that never calls
    /// [`record_poll_acks`] keeps the initial `false`, so the compiler drops
    /// the poll check from the ACK path.
    #[inline(always)]
    fn poll_ack_record() -> bool {
        unsafe { core::ptr::addr_of!(POLL_ACK_RECORD).read() }
    }

    pub fn clear_ack_frame_pending() {
        unsafe {
            let active =
                core::ptr::read_volatile(core::ptr::addr_of!(ACK_PENDING_ACTIVE)) as usize & 1;
            let next = active ^ 1;
            let tables = core::ptr::addr_of_mut!(ACK_PENDING_TABLES).cast::<AckPendingTable>();
            core::ptr::write_volatile(tables.add(next), AckPendingTable::new());
            compiler_fence(Ordering::Release);
            core::ptr::write_volatile(core::ptr::addr_of_mut!(ACK_PENDING_ACTIVE), next as u8);
        }
    }

    pub fn software_ack_stats() -> (u32, u32) {
        unsafe {
            (
                core::ptr::read_volatile(core::ptr::addr_of!(SOFTWARE_ACK_COUNT)),
                core::ptr::read_volatile(core::ptr::addr_of!(SOFTWARE_ACK_TIMEOUT_COUNT)),
            )
        }
    }

    pub fn csma_stats() -> CsmaStats {
        unsafe {
            CsmaStats {
                cca_attempts: core::ptr::read_volatile(core::ptr::addr_of!(CCA_ATTEMPT_COUNT)),
                cca_busy: core::ptr::read_volatile(core::ptr::addr_of!(CCA_BUSY_COUNT)),
                channel_access_failures: core::ptr::read_volatile(core::ptr::addr_of!(
                    CHANNEL_ACCESS_FAILURE_COUNT
                )),
            }
        }
    }

    /// Snapshot the bounded receive-path counters. See
    /// [`super::RxDiagnostics`] for how each field is meant to be read.
    pub fn rx_diagnostics() -> super::RxDiagnostics {
        let (queue_overflow, queue_evicted, queue_high_water) = irq_rx_queue_counters();
        unsafe {
            super::RxDiagnostics {
                frames_valid: core::ptr::read_volatile(core::ptr::addr_of!(RX_VALID_FRAME_COUNT)),
                invalid_length: core::ptr::read_volatile(core::ptr::addr_of!(
                    RX_INVALID_LENGTH_COUNT
                )),
                invalid_crc: core::ptr::read_volatile(core::ptr::addr_of!(RX_INVALID_CRC_COUNT)),
                dma_incomplete: core::ptr::read_volatile(core::ptr::addr_of!(
                    RX_DMA_INCOMPLETE_COUNT
                )),
                queue_overflow,
                queue_evicted,
                queue_high_water,
                serviced_irq: core::ptr::read_volatile(core::ptr::addr_of!(RX_SERVICED_IRQ_COUNT)),
                serviced_polled: core::ptr::read_volatile(core::ptr::addr_of!(
                    RX_SERVICED_POLLED_COUNT
                )),
                ack_withheld: core::ptr::read_volatile(core::ptr::addr_of!(
                    SOFTWARE_ACK_WITHHELD_COUNT
                )),
            }
        }
    }

    /// Highest 128 us average of the energy on the channel within the next
    /// `ticks`, but at most [`ENERGY_PIECE_TICKS`]: the caller repeats it for
    /// a longer measurement. Frames heard meanwhile are dropped, as IEEE
    /// 802.15.4 lets a device do during an energy scan.
    pub fn measure_energy(ticks: u32) -> u8 {
        let ticks = ticks.min(ENERGY_PIECE_TICKS);
        let restore_rx = begin_radio_operation();
        if !phy::rx_in_progress() {
            phy::set_trx_off();
            set_rx_armed(false);
            phy::rx_done_clear();
            rearm_rx(active_rx_ptr());
            timer::sleep_ticks(CCA_RX_SETTLE_TICKS);
        }

        let start = timer::now_ticks();
        let mut rssi = i32::from(i8::MIN);
        loop {
            rssi = rssi.max(average_rssi());
            if super::energy_piece_over(
                timer::now_ticks().wrapping_sub(start),
                ticks,
                RX_MAX_PPDU_TICKS,
                phy::rx_in_progress(),
                phy::rx_done(),
            ) {
                break;
            }
        }
        phy::set_trx_off();
        set_rx_armed(false);
        phy::rx_done_clear();
        end_radio_operation(restore_rx);

        (255 * (rssi.clamp(-99, -15) + 99) / 84) as u8
    }

    /// RSSI in dBm, averaged over [`CCA_SAMPLE_TICKS`].
    fn average_rssi() -> i32 {
        let start = timer::now_ticks();
        let mut sum = 0i32;
        let mut samples = 0i32;
        loop {
            sum += phy::rssi_dbm() as i32;
            samples += 1;
            if timer::now_ticks().wrapping_sub(start) >= CCA_SAMPLE_TICKS {
                return sum / samples;
            }
            unsafe { core::arch::asm!("nop") };
        }
    }

    /// Fixed bound for one Beacon Request TX: settle + on-air time at 250
    /// kb/s for a short command frame is well under 1 ms; 5 ms leaves
    /// generous margin without ever blocking indefinitely.
    pub const TX_TIMEOUT_TICKS: u32 = timer::TICKS_PER_MS * 5;

    /// Transmit after the HAL's complete unslotted CSMA-CA procedure with
    /// the IEEE 802.15.4 default parameters, without an ACK wait.
    pub fn send_mac_frame(mac_frame: &[u8]) -> TxOutcome {
        match send_mac_frame_csma(mac_frame, CsmaParams::DEFAULT, 0) {
            Ok(_) => TxOutcome::Sent,
            Err(outcome) => outcome,
        }
    }

    /// See [`super::Radio::transmit_csma`].
    pub fn send_mac_frame_csma(
        mac_frame: &[u8],
        csma: CsmaParams,
        ack_wait_ticks: u32,
    ) -> Result<Option<bool>, TxOutcome> {
        if mac_frame.len() > MAX_MAC_FRAME_LEN || (ack_wait_ticks != 0 && mac_frame.len() < 3) {
            return Err(TxOutcome::InvalidFrame);
        }
        let tx_ptr = core::ptr::addr_of_mut!(RF_TX_BUF) as *mut u8;
        let tx_slice = unsafe { core::slice::from_raw_parts_mut(tx_ptr, DMA_BUF_LEN) };
        // This call must execute in release builds: putting it inside
        // debug_assert! would remove the DMA-buffer write entirely.
        if frame::encode_tx_dma(tx_slice, mac_frame).is_err() {
            return Err(TxOutcome::InvalidFrame);
        }
        compiler_fence(Ordering::Release);

        let restore_rx = begin_radio_operation();
        set_rx_armed_after_tx(false);
        #[cfg(feature = "lab-radio-log")]
        lab_radio_log::set_ctx(lab_radio_log::CTX_CSMA);
        if !perform_csma_ca(csma) {
            #[cfg(feature = "lab-radio-log")]
            lab_radio_log::set_ctx(lab_radio_log::CTX_IDLE);
            end_radio_operation(restore_rx);
            return Err(TxOutcome::ChannelAccessFailure);
        }

        let rx_ptr = active_rx_ptr();
        phy::rx_done_clear();
        prepare_rx_dma(rx_ptr);

        phy::set_tx_dma_config(DMA_BUF_LEN as u16);
        phy::tx_done_clear();
        phy::set_tx_mode();
        set_rx_armed(false);
        // Settle delay before triggering DMA, matching the proven sensor-lab
        // sequence (PLL/analog settle after the mode-register write).
        timer::sleep_ticks(timer::ms(1) / 4); // ~0.25 ms fixed pause
        #[cfg(feature = "lab-radio-log")]
        let tx_start_ticks = timer::now_ticks();
        phy::tx_pkt(tx_ptr);

        let ok = timer::wait_until(TX_TIMEOUT_TICKS, phy::tx_done);
        if ok {
            phy::tx_done_clear();
            // An 802.15.4 ACK starts only 12 symbols after the transmitted
            // frame. Enter RX here, before returning to layout-sensitive
            // caller code, and leave the already-armed DMA buffer intact.
            phy::set_rx_mode();
            set_rx_armed(true);
            set_rx_armed_after_tx(true);
        } else {
            phy::set_trx_off();
            set_rx_armed(false);
        }
        #[cfg(feature = "lab-radio-log")]
        let window_ticks = {
            let done = timer::now_ticks();
            let seq = if mac_frame.len() >= 3 {
                mac_frame[2]
            } else {
                0
            };
            lab_radio_log::record(
                tx_start_ticks,
                seq,
                lab_radio_log::TX,
                mac_frame.len() as u16,
            );
            lab_radio_log::record(
                done,
                seq,
                lab_radio_log::TX_DONE,
                if ok {
                    (done.wrapping_sub(tx_start_ticks) / timer::TICKS_PER_US).min(0xFFFE) as u16
                } else {
                    0xFFFF
                },
            );
            lab_radio_log::set_ctx(lab_radio_log::CTX_ACK_WAIT);
            done
        };
        let outcome = if !ok {
            Err(TxOutcome::Timeout)
        } else if ack_wait_ticks == 0 {
            Ok(None)
        } else {
            let ack = wait_for_ack(mac_frame[2], ack_wait_ticks);
            #[cfg(feature = "lab-radio-log")]
            {
                let now = timer::now_ticks();
                lab_radio_log::record(
                    now,
                    mac_frame[2],
                    if ack.is_some() {
                        lab_radio_log::ACK_OK
                    } else {
                        lab_radio_log::ACK_EXPIRED
                    },
                    (now.wrapping_sub(window_ticks) / timer::TICKS_PER_US).min(0xFFFF) as u16,
                );
            }
            if super::idle_rx_state(restore_rx) == super::IdleRxState::Off {
                phy::set_trx_off();
                set_rx_armed(false);
                set_rx_armed_after_tx(false);
            }
            Ok(ack)
        };
        #[cfg(feature = "lab-radio-log")]
        lab_radio_log::set_ctx(lab_radio_log::CTX_IDLE);
        end_radio_operation(restore_rx);
        outcome
    }

    /// Poll RX completions for up to `timeout_ticks` until the Imm-Ack with
    /// `sequence` arrives. Other valid non-ACK frames go to the IRQ RX queue
    /// for the next receive window; foreign ACKs are dropped.
    fn wait_for_ack(sequence: u8, timeout_ticks: u32) -> Option<bool> {
        let start = timer::now_ticks();
        loop {
            if phy::rx_done()
                && let RawRxOutcome::Frame(frame) = take_completed_rx()
            {
                let data = frame.as_slice();
                if data.len() >= 3 && data[0] & 0x07 == 0x02 {
                    if data[2] == sequence {
                        return Some(data[0] & (1 << 4) != 0);
                    }
                } else {
                    push_irq_rx(frame);
                }
            }
            if timer::now_ticks().wrapping_sub(start) >= timeout_ticks {
                return None;
            }
            unsafe { core::arch::asm!("nop") };
        }
    }

    /// Encode and transmit a Beacon Request with the given sequence number.
    pub fn send_beacon_request(seq: u8) -> TxOutcome {
        let mac_frame = frame::beacon_request_mac_frame(seq);
        send_mac_frame(&mac_frame)
    }

    /// One received-frame classification, produced by [`rx_window`].
    #[derive(Debug, Clone, Copy)]
    pub enum RxOutcome {
        /// Length-valid, CRC-valid, and MAC-parseable as a Beacon frame.
        Beacon {
            info: BeaconInfo,
            len: u8,
            lqi: u8,
            rssi: i8,
        },
        /// A valid ACK, including the Frame Pending bit needed by polling.
        Ack { sequence: u8, frame_pending: bool },
        /// A valid MAC Association Response command.
        AssociationResponse(frame::AssociationResponse),
        /// Length check (`RF_ZIGBEE_PACKET_LENGTH_OK`) failed.
        InvalidLength,
        /// Length was valid but the CRC/status check failed.
        InvalidCrc,
        /// Length- and CRC-valid, but not parseable as a Beacon (e.g. an ACK
        /// or a different command/data frame received during the window).
        NotABeacon { len: u8, lqi: u8, rssi: i8 },
    }

    /// Fixed bound for one RX window: long enough to catch a coordinator's
    /// beacon response after a Beacon Request, short enough that the
    /// channel-cycle loop in `mac_test` makes visible progress. Tuned to
    /// the same ~10 ms window used by the sensor lab's proven `scan_one`.
    pub const RX_WINDOW_TICKS: u32 = timer::TICKS_PER_MS * 10;

    /// Enter RX and poll for up to [`RX_WINDOW_TICKS`], classifying up to
    /// `max_frames` received frames via `on_frame`. Always returns after the
    /// fixed deadline (or after `max_frames` frames, whichever is first) —
    /// "no infinite wait for radio status".
    pub fn rx_window(max_frames: u16, on_frame: impl FnMut(RxOutcome)) -> u32 {
        rx_window_for(RX_WINDOW_TICKS, max_frames, on_frame)
    }

    pub fn rx_window_for(
        timeout_ticks: u32,
        max_frames: u16,
        mut on_frame: impl FnMut(RxOutcome),
    ) -> u32 {
        rx_raw_window_for(timeout_ticks, max_frames, |outcome| match outcome {
            RawRxOutcome::Frame(frame) => classify_and_report(&frame, &mut on_frame),
            RawRxOutcome::InvalidLength => on_frame(RxOutcome::InvalidLength),
            RawRxOutcome::InvalidCrc => on_frame(RxOutcome::InvalidCrc),
        })
    }

    /// Receive validated MAC frames without classifying their frame type.
    /// FCS bytes are removed because TLSR8258 validates them in hardware.
    pub fn rx_raw_window_for(
        timeout_ticks: u32,
        max_frames: u16,
        mut on_frame: impl FnMut(RawRxOutcome),
    ) -> u32 {
        rx_raw_window_until(timeout_ticks, max_frames, |outcome| {
            on_frame(outcome);
            false
        })
    }

    /// Receive validated MAC frames until the deadline, frame limit, or the
    /// callback reports that the caller has obtained the frame it needs.
    pub fn rx_raw_window_until(
        timeout_ticks: u32,
        max_frames: u16,
        mut on_frame: impl FnMut(RawRxOutcome) -> bool,
    ) -> u32 {
        let restore_rx = begin_radio_operation();
        let rx_ptr = active_rx_ptr();
        #[cfg(feature = "lab-radio-log")]
        lab_radio_log::set_ctx(lab_radio_log::CTX_POLLED);

        if !take_rx_armed_after_tx() && !rx_is_armed() {
            phy::set_trx_off();
            set_rx_armed(false);
            phy::rx_done_clear();
            rearm_rx(rx_ptr);
        }

        let start = timer::now_ticks();
        let mut frames_seen: u16 = 0;
        loop {
            if frames_seen >= max_frames {
                break;
            }
            if let Some(frame) = pop_irq_rx() {
                frames_seen += 1;
                if on_frame(RawRxOutcome::Frame(frame)) {
                    break;
                }
                continue;
            }
            if timer::now_ticks().wrapping_sub(start) >= timeout_ticks {
                break;
            }
            if phy::rx_done() {
                let outcome = take_completed_rx();
                #[cfg(feature = "lab-rx-trace")]
                if let RawRxOutcome::Frame(frame) = &outcome {
                    lab_rx_trace::record_polled(frame);
                }
                increment_counter(core::ptr::addr_of_mut!(RX_SERVICED_POLLED_COUNT));
                frames_seen += 1;
                if on_frame(outcome) {
                    break;
                }
            }
            unsafe { core::arch::asm!("nop") };
        }
        let elapsed = timer::now_ticks().wrapping_sub(start);
        #[cfg(feature = "lab-radio-log")]
        lab_radio_log::set_ctx(lab_radio_log::CTX_IDLE);
        if super::idle_rx_state(restore_rx) == super::IdleRxState::Off {
            phy::set_trx_off();
            set_rx_armed(false);
        }
        end_radio_operation(restore_rx);
        elapsed
    }

    /// RF/DMA interrupt entry used by the always-on router application.
    ///
    /// The handler owns RX completion only while the CPU RF sources are
    /// enabled. A synchronous radio operation masks them, but the shared vector
    /// still runs for every other source (a timer, a GPIO), and must then leave
    /// the received frame to that operation: draining it here would hide the
    /// ACK a transmission waits for, or preempt a half-finished DMA rotation.
    ///
    /// As the owner it ACKs immediately, rotates DMA ownership, queues the
    /// frame, and restores continuous RX.
    #[inline(never)]
    #[unsafe(link_section = ".ram_code")]
    pub fn handle_irq() {
        #[cfg(feature = "lab-rx-trace")]
        lab_rx_trace::set_in_irq(true);
        let owns_rx = super::irq_owns_rx(
            unsafe { crate::mmio::r32(crate::mmio::REG_IRQ_MASK) },
            CPU_RX_IRQ_MASK,
        );
        if owns_rx && rx_on_when_idle() {
            // A second frame can finish while the first ACK and queue copy
            // are in progress. Drain a small fixed burst; if more remains,
            // preserve the pending source and let the CPU vector again.
            for _ in 0..2 {
                if !phy::rx_done() {
                    break;
                }
                queue_completed_rx();
                increment_counter(core::ptr::addr_of_mut!(RX_SERVICED_IRQ_COUNT));
            }
        }
        if owns_rx && !phy::rx_done() {
            clear_cpu_rx_irq_sources();
        }
        #[cfg(feature = "lab-rx-trace")]
        lab_rx_trace::set_in_irq(false);
        // TLSR8258 clears the global enable on IRQ entry. The proven lab
        // vector requires the handler to re-enable it before IRQ return.
        unsafe {
            crate::mmio::w8(crate::mmio::REG_IRQ_EN, 1);
        }
    }

    fn set_rx_armed_after_tx(armed: bool) {
        unsafe {
            core::ptr::write_volatile(
                core::ptr::addr_of_mut!(RX_ARMED_AFTER_TX),
                if armed { 1 } else { 0 },
            );
        }
    }

    fn set_rx_on_when_idle_flag(enabled: bool) {
        unsafe {
            core::ptr::write_volatile(
                core::ptr::addr_of_mut!(RX_ON_WHEN_IDLE),
                if enabled { 1 } else { 0 },
            );
        }
    }

    fn rx_on_when_idle() -> bool {
        unsafe { core::ptr::read_volatile(core::ptr::addr_of!(RX_ON_WHEN_IDLE)) != 0 }
    }

    fn set_rx_armed(armed: bool) {
        unsafe {
            core::ptr::write_volatile(core::ptr::addr_of_mut!(RX_ARMED), if armed { 1 } else { 0 });
        }
    }

    fn rx_is_armed() -> bool {
        unsafe { core::ptr::read_volatile(core::ptr::addr_of!(RX_ARMED)) != 0 }
    }

    fn begin_radio_operation() -> bool {
        let restore_rx = rx_on_when_idle();
        mask_cpu_rx_irq();
        // A frame may have completed immediately before the CPU mask was
        // changed. Own it before any operation clears RX status or DMA.
        if restore_rx && phy::rx_done() {
            queue_completed_rx_masked();
        }
        restore_rx
    }

    fn end_radio_operation(restore_rx: bool) {
        match super::idle_rx_state(restore_rx) {
            super::IdleRxState::Armed => {
                if phy::rx_done() {
                    queue_completed_rx_masked();
                }
                if !rx_is_armed() {
                    rearm_rx(active_rx_ptr());
                }
                enable_cpu_rx_irq();
            }
            super::IdleRxState::Off => {}
        }
    }

    /// Mask (disable) the CPU RX IRQ sources and report whether they were
    /// enabled beforehand.
    ///
    /// # Why this doesn't call `crate::irq::set_enabled`/`disable`
    ///
    /// [`crate::irq`] centralizes the *generic* `reg_irq_mask`/
    /// `reg_irq_src` read-modify-write/write-1-to-clear idiom, and this
    /// function's overall shape — save `reg_irq_en`, clear it, touch
    /// `reg_irq_mask`, restore `reg_irq_en` — is exactly that idiom. It
    /// still isn't expressed as a call through `crate::irq` because this
    /// function's *return value* (`was_enabled`, read from the mask
    /// register while `reg_irq_en` is known-clear) is part of its
    /// contract, and [`crate::irq::set_enabled`] does not report the
    /// previous state — adding that here would mean either changing
    /// `crate::irq`'s generic API's return type for every other caller
    /// (none of which need it) or duplicating the read anyway outside the
    /// masked window (racy: the mask could change between an unmasked
    /// read and this function's own masked write). The explicit
    /// `compiler_fence(Ordering::SeqCst)` between the `reg_irq_mask`
    /// write and the `reg_irq_en` restore is also specific to this RX
    /// hot path's proven-on-hardware ordering requirements (see
    /// `enable_cpu_rx_irq`'s own doc for the matching concern on the
    /// re-enable side) and has no equivalent in the generic helper.
    fn mask_cpu_rx_irq() -> bool {
        unsafe {
            let global = crate::mmio::r8(crate::mmio::REG_IRQ_EN);
            crate::mmio::w8(crate::mmio::REG_IRQ_EN, 0);
            let mask = crate::mmio::r32(crate::mmio::REG_IRQ_MASK);
            let was_enabled = mask & CPU_RX_IRQ_MASK != 0;
            crate::mmio::w32(crate::mmio::REG_IRQ_MASK, mask & !CPU_RX_IRQ_MASK);
            compiler_fence(Ordering::SeqCst);
            crate::mmio::w8(crate::mmio::REG_IRQ_EN, global);
            was_enabled
        }
    }

    fn restore_cpu_rx_irq(was_enabled: bool) {
        if was_enabled && rx_on_when_idle() {
            enable_cpu_rx_irq();
        }
    }

    /// Re-enable the CPU RX IRQ sources.
    ///
    /// # Why this doesn't call `crate::irq::enable`
    ///
    /// Unlike [`crate::irq::set_enabled`] (a pure `reg_irq_mask` toggle),
    /// this function performs a fixed *sequence* around that toggle that
    /// is load-bearing for this RX path specifically: it conditionally
    /// clears stale CPU latches (only if a frame did *not* just complete
    /// in the handoff window — see the inline comment), then sets the
    /// mask bits, then unconditionally forces `reg_irq_en`'s bit 0 on
    /// (`global | 1`) rather than restoring whatever `reg_irq_en` held
    /// before this call, because every call site reaches this function
    /// specifically to (re)establish "RX IRQs are live", not to restore
    /// an arbitrary prior global-enable state. `crate::irq::enable` only
    /// does the last of those three steps' register (`reg_irq_mask`)
    /// half, and does not touch `reg_irq_en` or `reg_irq_src` at all —
    /// composing it with separate calls for the other two steps would
    /// reopen exactly the same race across independent masked windows
    /// this function's single critical section is proven to close. This
    /// stays hand-rolled by design; see [`mask_cpu_rx_irq`]'s doc for the
    /// matching concern on the mask side.
    fn enable_cpu_rx_irq() {
        unsafe {
            let global = crate::mmio::r8(crate::mmio::REG_IRQ_EN);
            crate::mmio::w8(crate::mmio::REG_IRQ_EN, 0);
            // Clear only stale CPU latches. If RX completed in the narrow
            // handoff between the caller's last status check and this mask
            // update, preserve its source so enabling the mask vectors it.
            if !phy::rx_done() {
                clear_cpu_rx_irq_sources();
            }
            let mask = crate::mmio::r32(crate::mmio::REG_IRQ_MASK);
            crate::mmio::w32(crate::mmio::REG_IRQ_MASK, mask | CPU_RX_IRQ_MASK);
            compiler_fence(Ordering::SeqCst);
            crate::mmio::w8(crate::mmio::REG_IRQ_EN, global | 1);
        }
    }

    /// Acknowledge (write-1-to-clear) both [`CPU_RX_IRQ_MASK`] bits in
    /// `reg_irq_src` in one `w32`. Equivalent in effect to calling
    /// [`crate::irq::clear_pending`] once each for
    /// [`crate::irq::IrqSource::Dma`] and [`crate::irq::IrqSource::ZbRt`],
    /// but kept as a single combined write here (not migrated) since this
    /// is always called from inside [`enable_cpu_rx_irq`]'s own
    /// `reg_irq_en`-masked critical section, and splitting it into two
    /// separate `crate::irq` calls would not change the generated code,
    /// only add call overhead in an RX-path hot function.
    fn clear_cpu_rx_irq_sources() {
        unsafe {
            crate::mmio::w32(crate::mmio::REG_IRQ_SRC, CPU_RX_IRQ_MASK);
        }
    }

    fn rx_buffer_ptr(index: u8) -> *mut u8 {
        debug_assert!(index < 2);
        unsafe {
            core::ptr::addr_of_mut!(RF_RX_BUF)
                .cast::<DmaBuf>()
                .add(index as usize)
                .cast::<u8>()
        }
    }

    fn active_rx_index() -> u8 {
        unsafe { core::ptr::read_volatile(core::ptr::addr_of!(ACTIVE_RX_INDEX)) & 1 }
    }

    fn set_active_rx_index(index: u8) {
        unsafe {
            core::ptr::write_volatile(core::ptr::addr_of_mut!(ACTIVE_RX_INDEX), index & 1);
        }
    }

    fn active_rx_ptr() -> *mut u8 {
        rx_buffer_ptr(active_rx_index())
    }

    fn rotate_rx_buffer() -> *mut u8 {
        let next = active_rx_index() ^ 1;
        set_active_rx_index(next);
        rx_buffer_ptr(next)
    }

    fn take_rx_armed_after_tx() -> bool {
        unsafe {
            let ptr = core::ptr::addr_of_mut!(RX_ARMED_AFTER_TX);
            let armed = core::ptr::read_volatile(ptr) != 0;
            core::ptr::write_volatile(ptr, 0);
            armed
        }
    }

    fn prepare_rx_dma(rx_ptr: *mut u8) {
        unsafe {
            core::ptr::write_volatile(rx_ptr, 0);
            core::ptr::write_volatile(rx_ptr.add(4), 0);
        }
        phy::set_rx_buffer(rx_ptr);
        phy::enable_dma_rx();
    }

    fn rearm_rx(rx_ptr: *mut u8) {
        prepare_rx_dma(rx_ptr);
        phy::set_rx_mode();
        set_rx_armed(true);
    }

    #[inline(never)]
    #[unsafe(link_section = ".ram_code")]
    fn take_completed_rx() -> RawRxOutcome {
        // Lab: was the baseband still inside a packet when RX-done was seen?
        #[cfg(feature = "lab-radio-log")]
        if phy::rx_in_progress() {
            lab_radio_log::note_rx_done_mid_packet();
        }
        // Anchor RX->TX settling before clearing status or parsing. The
        // pending lookup and ACK encoding run inside the hardware settle.
        let rx_complete_ticks = timer::now_ticks();
        // Diagnostic only, sampled before `rx_done_clear()` destroys the
        // latch: did the RX DMA writeback finish before this frame was
        // consumed? One register read, absorbed by the settle below.
        if !phy::rx_dma_done() {
            increment_counter(core::ptr::addr_of_mut!(RX_DMA_INCOMPLETE_COUNT));
        }
        phy::rx_done_clear();
        compiler_fence(Ordering::Acquire);
        let completed_rx_ptr = active_rx_ptr();
        let next_rx_ptr = rotate_rx_buffer();
        phy::disable_dma_rx();
        phy::disable_rx_mode();
        phy::set_tx_dma_config(DMA_BUF_LEN as u16);
        phy::tx_done_clear();
        phy::set_tx_mode();
        set_rx_armed(false);
        prepare_rx_dma(next_rx_ptr);
        let ack = maybe_send_software_ack(completed_rx_ptr, rx_complete_ticks);
        if ack == AckPath::NotSent {
            rearm_rx(next_rx_ptr);
        }

        let completed =
            unsafe { core::slice::from_raw_parts(completed_rx_ptr.cast_const(), DMA_BUF_LEN) };
        // The poll's ACK decision travels with its frame through the queue
        // (parents only: in an end device the flag folds to 0).
        let poll_flag = if poll_ack_record() && ack == AckPath::PollWithoutPending {
            super::POLL_ACKED_WITHOUT_FRAME_PENDING
        } else {
            0
        };
        let outcome = decode_received_frame(completed, poll_flag);
        #[cfg(feature = "lab-radio-log")]
        lab_radio_log::record_rx(
            completed,
            rx_complete_ticks,
            match outcome {
                RawRxOutcome::Frame(_) => lab_radio_log::RX_OK,
                RawRxOutcome::InvalidCrc => lab_radio_log::RX_CRC,
                RawRxOutcome::InvalidLength => lab_radio_log::RX_LEN,
            },
        );
        outcome
    }

    #[inline(always)]
    fn queue_completed_rx() {
        if let RawRxOutcome::Frame(frame) = take_completed_rx() {
            push_irq_rx(frame);
        }
    }

    /// [`queue_completed_rx`] for the callers outside the interrupt handler.
    /// Out of line, so that the frame it copies is on their stack only once
    /// and only during the call.
    #[inline(never)]
    fn queue_completed_rx_masked() {
        queue_completed_rx();
    }

    fn clear_irq_rx_queue() {
        unsafe {
            (*core::ptr::addr_of_mut!(IRQ_RX_QUEUE)).clear();
        }
    }

    /// Queue one length/CRC-valid frame for the polled MAC windows.
    ///
    /// Runs after [`maybe_send_software_ack`] has already transmitted, so
    /// neither the header classification nor a possible eviction can eat
    /// into the RX->ACK turnaround budget.
    ///
    /// # Exclusion
    ///
    /// Queue mutation is limited to this function and [`pop_irq_rx`], and
    /// those two can never run concurrently: every producer path other than
    /// [`handle_irq`] already sits behind [`begin_radio_operation`]'s
    /// `mask_cpu_rx_irq()`, the single consumer ([`rx_raw_window_until`]) runs
    /// entirely inside that same mask, and [`handle_irq`] stays out while the
    /// mask is set, whichever interrupt entered the vector.
    /// [`irq_rx_queue_counters`] briefly takes the same mask for a coherent
    /// read-only snapshot. The `compiler_fence`s keep queue stores from being
    /// reordered across the mask/unmask boundary.
    fn push_irq_rx(frame: ReceivedFrame) {
        let filter = unsafe { core::ptr::read_volatile(core::ptr::addr_of!(ACK_FILTER)) };
        let priority = super::classify_rx_priority(
            frame.as_slice(),
            &RxAddressFilter {
                pan_id: filter.pan_id,
                short_address: filter.short_address,
                extended_address: filter.extended_address,
                enabled: filter.enabled != 0 && filter.promiscuous == 0,
            },
        );
        // Frames no consumer can use never take a slot. They are still
        // counted in `frames_valid` and were already acknowledged if due.
        if !super::rx_queue_admits(priority) {
            return;
        }
        compiler_fence(Ordering::Release);
        // The return value is intentionally unused here: `RxQueue` already
        // accounts for every outcome in its own cumulative counters, which
        // `rx_diagnostics()` exports. There is no silent failure path.
        let _outcome: RxQueuePush =
            unsafe { (*core::ptr::addr_of_mut!(IRQ_RX_QUEUE)).push(frame, priority) };
        #[cfg(feature = "lab-rx-trace")]
        if _outcome != RxQueuePush::Queued
            || (priority == RxPriority::Local && lab_rx_trace::record_local())
        {
            lab_rx_trace::record(&frame, priority, _outcome);
        }
        compiler_fence(Ordering::Release);
    }

    fn pop_irq_rx() -> Option<ReceivedFrame> {
        compiler_fence(Ordering::Acquire);
        let frame = unsafe { (*core::ptr::addr_of_mut!(IRQ_RX_QUEUE)).pop() };
        #[cfg(feature = "lab-rx-trace")]
        if frame.is_some() {
            lab_rx_trace::note_pop();
        }
        compiler_fence(Ordering::Acquire);
        frame
    }

    /// Lab-only attribution of receive-queue overflows.
    ///
    /// Every overflow (eviction or outright drop) appends one record to a
    /// fixed ring that a debugger reads over SWire (`TLSR_LAB_RX_TRACE`).
    /// Records hold the arrival's MAC/NWK header prefix, the queue state,
    /// the time since the consumer last popped a frame, and — when the
    /// overflow was taken in the RF interrupt — the interrupted main-loop
    /// return address saved by the vector's first `push {lr}`, which
    /// identifies the code that was not draining the queue. Never built
    /// into production images.
    #[cfg(feature = "lab-rx-trace")]
    pub mod lab_rx_trace {
        use super::super::{IRQ_RX_QUEUE_CAPACITY, RxPriority, RxQueuePush};
        use super::{IRQ_RX_QUEUE, ReceivedFrame};
        use crate::timer;

        const ENTRIES: usize = 24;
        const HEAD_BYTES: usize = 24;
        const MAGIC: u32 = 0x5452_584C; // "LXRT"

        #[derive(Clone, Copy)]
        #[repr(C)]
        struct Entry {
            ticks: u32,
            irq_lr: u32,
            since_pop: u32,
            len: u8,
            local: u8,
            priority: u8,
            /// bit0 evicted, bit2 queued (neither: dropped), bit3 taken by
            /// a polled window (bypassed the queue), bit1 IRQ context,
            /// bit7 valid.
            flags: u8,
            psdu_len: u8,
            reserved: [u8; 3],
            head: [u8; HEAD_BYTES],
        }

        #[repr(C)]
        pub struct Trace {
            magic: u32,
            count: u32,
            last_pop: u32,
            in_irq: u32,
            entries: [Entry; ENTRIES],
            /// Debugger-armed: non-zero also records every *queued* frame
            /// unicast to this node, to see what reached the HAL during a
            /// short protocol window (e.g. a Transport-Key wait). Appended
            /// so the offsets above stay stable.
            record_local: u32,
        }

        const EMPTY: Entry = Entry {
            ticks: 0,
            irq_lr: 0,
            since_pop: 0,
            len: 0,
            local: 0,
            priority: 0,
            flags: 0,
            psdu_len: 0,
            reserved: [0; 3],
            head: [0; HEAD_BYTES],
        };

        #[unsafe(no_mangle)]
        #[used]
        pub static mut TLSR_LAB_RX_TRACE: Trace = Trace {
            magic: 0,
            count: 0,
            last_pop: 0,
            in_irq: 0,
            entries: [EMPTY; ENTRIES],
            record_local: 0,
        };

        #[inline(always)]
        pub fn record_local() -> bool {
            unsafe {
                core::ptr::read_volatile(core::ptr::addr_of!(TLSR_LAB_RX_TRACE.record_local)) != 0
            }
        }

        unsafe extern "C" {
            static _irq_stack_top: u8;
        }

        #[inline(always)]
        pub fn set_in_irq(active: bool) {
            unsafe {
                core::ptr::write_volatile(
                    core::ptr::addr_of_mut!(TLSR_LAB_RX_TRACE.in_irq),
                    active as u32,
                );
            }
        }

        pub fn note_pop() {
            unsafe {
                core::ptr::write_volatile(
                    core::ptr::addr_of_mut!(TLSR_LAB_RX_TRACE.last_pop),
                    timer::now_ticks(),
                );
            }
        }

        /// Record a frame a polled receive window took straight from the
        /// radio, bypassing the queue, when it is unicast to this node and
        /// [`record_local`] is armed.
        pub fn record_polled(frame: &ReceivedFrame) {
            if !record_local() {
                return;
            }
            let filter =
                unsafe { core::ptr::read_volatile(core::ptr::addr_of!(super::ACK_FILTER)) };
            let priority = super::super::classify_rx_priority(
                frame.as_slice(),
                &super::super::RxAddressFilter {
                    pan_id: filter.pan_id,
                    short_address: filter.short_address,
                    extended_address: filter.extended_address,
                    enabled: filter.enabled != 0 && filter.promiscuous == 0,
                },
            );
            if priority == RxPriority::Local {
                record_with(frame, priority, RxQueuePush::Queued, 0x08);
            }
        }

        pub fn record(frame: &ReceivedFrame, priority: RxPriority, outcome: RxQueuePush) {
            record_with(frame, priority, outcome, 0);
        }

        fn record_with(
            frame: &ReceivedFrame,
            priority: RxPriority,
            outcome: RxQueuePush,
            extra_flags: u8,
        ) {
            let now = timer::now_ticks();
            unsafe {
                let trace = &mut *core::ptr::addr_of_mut!(TLSR_LAB_RX_TRACE);
                let queue = &*core::ptr::addr_of!(IRQ_RX_QUEUE);
                trace.magic = MAGIC;
                let in_irq = core::ptr::read_volatile(&trace.in_irq) != 0;
                let irq_lr = if in_irq {
                    let top = core::ptr::addr_of!(_irq_stack_top) as *const u32;
                    core::ptr::read_volatile(top.sub(1))
                } else {
                    0
                };
                let mut local = 0u8;
                for position in 0..queue.len as usize {
                    if queue.priorities[queue.slot_at(position)] == RxPriority::Local {
                        local += 1;
                    }
                }
                let psdu = frame.as_slice();
                let mut head = [0u8; HEAD_BYTES];
                let copied = psdu.len().min(HEAD_BYTES);
                head[..copied].copy_from_slice(&psdu[..copied]);
                let index = trace.count as usize % ENTRIES;
                trace.entries[index] = Entry {
                    ticks: now,
                    irq_lr,
                    since_pop: now.wrapping_sub(trace.last_pop),
                    len: queue.len.min(IRQ_RX_QUEUE_CAPACITY as u8),
                    local,
                    priority: priority as u8,
                    flags: 0x80
                        | (outcome == RxQueuePush::Evicted) as u8
                        | ((in_irq as u8) << 1)
                        | (((outcome == RxQueuePush::Queued) as u8) << 2)
                        | extra_flags,
                    psdu_len: psdu.len() as u8,
                    reserved: [0; 3],
                    head,
                };
                core::ptr::write_volatile(&mut trace.count, trace.count.wrapping_add(1));
            }
        }
    }

    /// Lab-only radio event log for sniffer correlation of the ACK paths.
    ///
    /// Every RX completion (valid, CRC or length failure), every
    /// [`send_mac_frame_csma`] transmission, its TX-done latency and the
    /// outcome of its ACK wait append one 8-byte record to a ring a debugger
    /// polls over SWire (`TLSR_LAB_RADIO_LOG`). Records are written after
    /// the software-ACK decision and after the TX->RX switch, so they never
    /// sit inside a turnaround. Never built into production images.
    ///
    /// Record: `[ticks, seq | kind << 8 | aux << 16]`. `kind` bits 0..2:
    /// 0 RX valid, 1 RX CRC failure, 2 RX length failure, 3 TX start
    /// (`aux` = PSDU length), 4 TX done (`aux` = us since TX start, 0xFFFF
    /// on timeout), 5 ACK matched, 6 ACK window expired (`aux` = us since
    /// the window opened), 7 CSMA backoff start; bits 3..4 context: 0
    /// idle/IRQ, 1 polled window,
    /// 2 CSMA, 3 ACK wait; bit 5 software ACK sent, bit 6 software ACK
    /// withheld, bit 7 software ACK TX timeout. RX `aux` = PSDU length |
    /// RSSI byte << 8. RX `ticks` is the RX-completion anchor taken before
    /// the software ACK.
    #[cfg(feature = "lab-radio-log")]
    pub mod lab_radio_log {
        pub const RX_OK: u8 = 0;
        pub const RX_CRC: u8 = 1;
        pub const RX_LEN: u8 = 2;
        pub const TX: u8 = 3;
        pub const TX_DONE: u8 = 4;
        pub const ACK_OK: u8 = 5;
        pub const ACK_EXPIRED: u8 = 6;
        /// CSMA backoff iteration start (`seq` = backoffs so far, `aux` =
        /// raw RX state register | RX-done << 8) right before TRX off.
        pub const CSMA_BEGIN: u8 = 7;
        pub const CTX_IDLE: u8 = 0;
        pub const CTX_POLLED: u8 = 1 << 3;
        pub const CTX_CSMA: u8 = 2 << 3;
        pub const CTX_ACK_WAIT: u8 = 3 << 3;
        pub const ACK_SENT: u8 = 1 << 5;
        pub const ACK_WITHHELD: u8 = 1 << 6;
        pub const ACK_TIMEOUT: u8 = 1 << 7;

        /// Bounded by the router's 4 KiB static-RAM/stack-guard margin; the
        /// host polls the ring faster than it wraps.
        const ENTRIES: usize = 64;
        const MAGIC: u32 = 0x474C_524C; // "LRLG"

        #[repr(C)]
        pub struct Log {
            magic: u32,
            count: u32,
            ctx: u32,
            ack: u32,
            entries: [[u32; 2]; ENTRIES],
            /// RX completions serviced while the baseband was still inside
            /// a packet (`reg 0x448` bit 5).
            rx_done_mid_packet: u32,
        }

        #[unsafe(no_mangle)]
        #[used]
        pub static mut TLSR_LAB_RADIO_LOG: Log = Log {
            magic: 0,
            count: 0,
            ctx: 0,
            ack: 0,
            entries: [[0; 2]; ENTRIES],
            rx_done_mid_packet: 0,
        };

        #[inline(never)]
        pub fn note_rx_done_mid_packet() {
            unsafe {
                let log = &mut *core::ptr::addr_of_mut!(TLSR_LAB_RADIO_LOG);
                core::ptr::write_volatile(
                    &mut log.rx_done_mid_packet,
                    log.rx_done_mid_packet.wrapping_add(1),
                );
            }
        }

        #[inline(always)]
        pub fn set_ctx(ctx: u8) {
            unsafe {
                core::ptr::write_volatile(
                    core::ptr::addr_of_mut!(TLSR_LAB_RADIO_LOG.ctx),
                    ctx as u32,
                )
            }
        }

        #[inline(always)]
        pub fn ctx() -> u8 {
            unsafe { core::ptr::read_volatile(core::ptr::addr_of!(TLSR_LAB_RADIO_LOG.ctx)) as u8 }
        }

        /// Software-ACK decision of the RX completion in progress.
        #[inline(always)]
        pub fn note_ack(flags: u8) {
            unsafe {
                core::ptr::write_volatile(
                    core::ptr::addr_of_mut!(TLSR_LAB_RADIO_LOG.ack),
                    flags as u32,
                )
            }
        }

        #[inline(always)]
        pub fn take_ack() -> u8 {
            unsafe {
                let ptr = core::ptr::addr_of_mut!(TLSR_LAB_RADIO_LOG.ack);
                let flags = core::ptr::read_volatile(ptr) as u8;
                core::ptr::write_volatile(ptr, 0);
                flags
            }
        }

        #[inline(never)]
        pub fn record(ticks: u32, seq: u8, kind: u8, aux: u16) {
            unsafe {
                let log = &mut *core::ptr::addr_of_mut!(TLSR_LAB_RADIO_LOG);
                log.magic = MAGIC;
                let count = core::ptr::read_volatile(&log.count);
                let index = count as usize % ENTRIES;
                core::ptr::write_volatile(
                    &mut log.entries[index],
                    [ticks, seq as u32 | (kind as u32) << 8 | (aux as u32) << 16],
                );
                core::ptr::write_volatile(&mut log.count, count.wrapping_add(1));
            }
        }

        /// Log one RX completion from its raw DMA buffer.
        #[inline(never)]
        pub fn record_rx(buf: &[u8], ticks: u32, outcome: u8) {
            let total = buf[0] as usize;
            let len = buf[4];
            let seq = if len >= 3 { buf[7] } else { 0 };
            let rssi = if (1..=136).contains(&total) {
                buf[total + 2]
            } else {
                0
            };
            let kind = outcome | ctx() | take_ack();
            record(ticks, seq, kind, len as u16 | (rssi as u16) << 8);
        }
    }

    fn irq_rx_queue_counters() -> (u32, u32, u8) {
        let restore_irq = mask_cpu_rx_irq();
        compiler_fence(Ordering::Acquire);
        let queue = core::ptr::addr_of!(IRQ_RX_QUEUE);
        let counters = unsafe {
            (
                core::ptr::read_volatile(core::ptr::addr_of!((*queue).overflow)),
                core::ptr::read_volatile(core::ptr::addr_of!((*queue).evicted)),
                core::ptr::read_volatile(core::ptr::addr_of!((*queue).high_water)),
            )
        };
        compiler_fence(Ordering::Acquire);
        restore_cpu_rx_irq(restore_irq);
        counters
    }

    struct CsmaReceiver;

    impl super::BackoffReceiver for CsmaReceiver {
        type Buffer = *mut u8;

        #[inline(always)]
        fn finish_reception(&mut self) -> bool {
            finish_reception()
        }

        #[inline(always)]
        fn stop(&mut self) {
            phy::set_trx_off();
            set_rx_armed(false);
            phy::rx_done_clear();
        }

        #[inline(always)]
        fn active_buffer(&self) -> *mut u8 {
            active_rx_ptr()
        }

        #[inline(always)]
        fn receive_into(&mut self, buffer: *mut u8) {
            rearm_rx(buffer);
        }
    }

    impl super::CsmaRadio for CsmaReceiver {
        const SETTLE: u32 = CCA_RX_SETTLE_TICKS;
        const SLOT: u32 = UNIT_BACKOFF_TICKS;
        const LONGEST_FRAME: u32 = RX_MAX_PPDU_TICKS;

        #[inline(always)]
        fn random(&mut self) -> u32 {
            next_random()
        }

        #[inline(always)]
        fn begin_backoff(&mut self, _backoffs: u8) {
            #[cfg(feature = "lab-radio-log")]
            lab_radio_log::record(
                timer::now_ticks(),
                _backoffs,
                lab_radio_log::CSMA_BEGIN,
                phy::rx_state_raw() as u16 | (phy::rx_done() as u16) << 8,
            );
        }

        #[inline(always)]
        fn now(&self) -> u32 {
            timer::now_ticks()
        }

        #[inline(always)]
        fn take_completed(&mut self) -> bool {
            let completed = phy::rx_done();
            if completed {
                queue_completed_rx_masked();
            }
            completed
        }

        #[inline(always)]
        fn receiving(&self) -> bool {
            phy::rx_in_progress()
        }

        #[inline(always)]
        fn channel_is_clear(&mut self) -> bool {
            increment_counter(core::ptr::addr_of_mut!(CCA_ATTEMPT_COUNT));
            channel_is_clear()
        }

        #[inline(always)]
        fn count_busy(&mut self) {
            increment_counter(core::ptr::addr_of_mut!(CCA_BUSY_COUNT));
        }

        #[inline(always)]
        fn count_failure(&mut self) {
            increment_counter(core::ptr::addr_of_mut!(CHANNEL_ACCESS_FAILURE_COUNT));
        }
    }

    fn perform_csma_ca(csma: CsmaParams) -> bool {
        super::csma_ca(&mut CsmaReceiver, csma)
    }

    /// Let a frame the baseband is still receiving complete, and queue it,
    /// before the caller turns the transceiver off.
    ///
    /// Turning the transceiver off in the middle of a reception does not
    /// only lose that frame: the aborted reception corrupts the next one
    /// the radio receives (RX-done about 320 us into it, with PHR 0 or a
    /// shifted PSDU in the DMA buffer). CSMA-CA started every backoff with
    /// TRX off; when that cut off a frame, the next reception after the
    /// transmission failed in 27 of 31 lab cases, and that reception is the
    /// ACK of a unicast or a frame this node has to ACK. A completed frame
    /// still waiting for service is queued too instead of being cleared.
    /// Bounded by the longest PPDU. `true` when there was such a frame.
    // Out of line: inlined into the CSMA loop it deepened the sensor and ED
    // rejoin stack chains past their gates.
    #[inline(never)]
    fn finish_reception() -> bool {
        let receiving = phy::rx_in_progress();
        if receiving {
            let start = timer::now_ticks();
            while !phy::rx_done()
                && phy::rx_in_progress()
                && timer::now_ticks().wrapping_sub(start) < RX_MAX_PPDU_TICKS
            {
                unsafe { core::arch::asm!("nop") };
            }
        }
        let received = phy::rx_done();
        if received {
            queue_completed_rx_masked();
        }
        receiving || received
    }

    fn channel_is_clear() -> bool {
        let start = timer::now_ticks();
        let mut sum = 0i32;
        let mut samples = 0i32;
        loop {
            sum += phy::rssi_dbm() as i32;
            samples += 1;
            if phy::rx_done() {
                queue_completed_rx_masked();
                return false;
            }
            if timer::now_ticks().wrapping_sub(start) >= CCA_SAMPLE_TICKS {
                break;
            }
            unsafe { core::arch::asm!("nop") };
        }
        sum / samples <= CCA_THRESHOLD_DBM as i32
    }

    fn next_random() -> u32 {
        unsafe {
            let ptr = core::ptr::addr_of_mut!(CSMA_RNG_STATE);
            let mut value = core::ptr::read_volatile(ptr)
                ^ timer::now_ticks().rotate_left(11)
                ^ ((phy::rssi_dbm() as u8 as u32) << 24);
            if value == 0 {
                value = 0xA536_6B4D;
            }
            value ^= value << 13;
            value ^= value >> 17;
            value ^= value << 5;
            core::ptr::write_volatile(ptr, value);
            value
        }
    }

    fn increment_counter(ptr: *mut u32) {
        unsafe {
            let value = core::ptr::read_volatile(ptr);
            core::ptr::write_volatile(ptr, value.wrapping_add(1));
        }
    }

    /// What [`maybe_send_software_ack`] did with a completed frame.
    #[derive(Clone, Copy, PartialEq, Eq)]
    enum AckPath {
        /// No ACK; the caller re-arms RX.
        NotSent,
        /// The ACK path ran and restored RX (even when TX timed out).
        Sent,
        /// As `Sent`, for a Data Request answered with Frame Pending = 0
        /// while a parent asked for that record ([`record_poll_acks`]).
        PollWithoutPending,
    }

    /// Send the Imm-Ack for the completed frame at `rx_ptr` if it is due.
    #[inline(never)]
    #[unsafe(link_section = ".ram_code")]
    fn maybe_send_software_ack(rx_ptr: *mut u8, rx_complete_ticks: u32) -> AckPath {
        let filter = unsafe { core::ptr::read_volatile(core::ptr::addr_of!(ACK_FILTER)) };
        if filter.enabled == 0 {
            return AckPath::NotSent;
        }

        let total_len = unsafe { core::ptr::read_volatile(rx_ptr) } as usize;
        let payload_len = unsafe { core::ptr::read_volatile(rx_ptr.add(4)) } as usize;
        if total_len == 0 || total_len > 136 || total_len != payload_len + 9 || payload_len < 7 {
            return AckPath::NotSent;
        }
        let status = unsafe { core::ptr::read_volatile(rx_ptr.add(total_len + 3)) };
        if status & 0x51 != 0x10 {
            return AckPath::NotSent;
        }

        let frame_control =
            u16::from_le_bytes(
                [unsafe { core::ptr::read_volatile(rx_ptr.add(5)) }, unsafe {
                    core::ptr::read_volatile(rx_ptr.add(6))
                }],
            );
        if frame_control & (1 << 5) == 0 {
            return AckPath::NotSent;
        }

        let destination_pan =
            u16::from_le_bytes(
                [unsafe { core::ptr::read_volatile(rx_ptr.add(8)) }, unsafe {
                    core::ptr::read_volatile(rx_ptr.add(9))
                }],
            );
        if destination_pan != filter.pan_id && destination_pan != 0xFFFF {
            return AckPath::NotSent;
        }

        let destination_mode = (frame_control >> 10) & 0x03;
        let addressed_to_us = match destination_mode {
            0x02 => {
                let destination = u16::from_le_bytes([
                    unsafe { core::ptr::read_volatile(rx_ptr.add(10)) },
                    unsafe { core::ptr::read_volatile(rx_ptr.add(11)) },
                ]);
                filter.short_address != 0xFFFF && destination == filter.short_address
            }
            0x03 if payload_len >= 13 => {
                let mut matches = true;
                let mut index = 0;
                while index < 8 {
                    let byte = unsafe { core::ptr::read_volatile(rx_ptr.add(10 + index)) };
                    matches &= byte == filter.extended_address[index];
                    index += 1;
                }
                matches
            }
            _ => false,
        };
        if !addressed_to_us {
            return AckPath::NotSent;
        }
        // An ACK-requested frame addressed to us classifies as
        // `RxPriority::Local`. If the receive queue is already full of
        // frames at least that important, `push_irq_rx` will drop it, and
        // an ACK would make that loss silent: the originator would never
        // retransmit. Withholding the ACK (IEEE 802.15.4 only acknowledges
        // frames the MAC accepted) lets the sender's macMaxFrameRetries
        // deliver it after the consumer drains the queue. Only reachable
        // while the queue is full, so the normal turnaround is unchanged.
        if unsafe { (*core::ptr::addr_of!(IRQ_RX_QUEUE)).would_drop(RxPriority::Local) } {
            #[cfg(feature = "lab-radio-log")]
            lab_radio_log::note_ack(lab_radio_log::ACK_WITHHELD);
            unsafe {
                let ptr = core::ptr::addr_of_mut!(SOFTWARE_ACK_WITHHELD_COUNT);
                core::ptr::write_volatile(ptr, core::ptr::read_volatile(ptr).wrapping_add(1));
            }
            return AckPath::NotSent;
        }

        let sequence = unsafe { core::ptr::read_volatile(rx_ptr.add(7)) };
        let poll: Option<bool> = if payload_len >= 2 {
            let psdu = unsafe {
                core::slice::from_raw_parts(rx_ptr.add(5), payload_len.saturating_sub(2))
            };
            // Only a Data Request can carry Frame Pending. The match runs
            // inlined here in `.ram_code`: see `data_request_pending`.
            let active = unsafe {
                core::ptr::read_volatile(core::ptr::addr_of!(ACK_PENDING_ACTIVE)) as usize
            } & 1;
            // The main loop only rewrites the inactive snapshot and then
            // publishes it, so the active one is stable while it is read.
            let table = unsafe {
                &*core::ptr::addr_of!(ACK_PENDING_TABLES)
                    .cast::<AckPendingTable>()
                    .add(active)
            };
            unsafe {
                table.poll_ack_parsed(psdu.as_ptr(), psdu.len(), frame_control, destination_pan)
            }
        } else {
            None
        };
        let sent = send_ack_fast(sequence, poll == Some(true), rx_complete_ticks);
        #[cfg(feature = "lab-radio-log")]
        lab_radio_log::note_ack(if sent {
            lab_radio_log::ACK_SENT
        } else {
            lab_radio_log::ACK_TIMEOUT
        });
        if sent {
            unsafe {
                let count = core::ptr::read_volatile(core::ptr::addr_of!(SOFTWARE_ACK_COUNT));
                core::ptr::write_volatile(
                    core::ptr::addr_of_mut!(SOFTWARE_ACK_COUNT),
                    count.wrapping_add(1),
                );
            }
        } else {
            unsafe {
                let count =
                    core::ptr::read_volatile(core::ptr::addr_of!(SOFTWARE_ACK_TIMEOUT_COUNT));
                core::ptr::write_volatile(
                    core::ptr::addr_of_mut!(SOFTWARE_ACK_TIMEOUT_COUNT),
                    count.wrapping_add(1),
                );
            }
        }
        // The next DMA buffer was armed before filtering; send_ack_fast()
        // restores RX even when TX completion times out. A poll answered
        // with Frame Pending = 0 is reported for its queued frame; as on the
        // core's software-ACK path this is the decision, whether or not the
        // ACK got on air (the child repeats an unacknowledged poll).
        if poll_ack_record() && poll == Some(false) {
            AckPath::PollWithoutPending
        } else {
            AckPath::Sent
        }
    }

    #[inline(never)]
    #[unsafe(link_section = ".ram_code")]
    fn send_ack_fast(sequence: u8, frame_pending: bool, rx_complete_ticks: u32) -> bool {
        // RX completion runs either in the RF IRQ or with that IRQ masked by
        // a synchronous operation. Only this path owns RF_ACK_TX_BUF.
        let tx_ptr = core::ptr::addr_of_mut!(RF_ACK_TX_BUF) as *mut u8;
        // DMA length 4, then PHR 5, frame control, sequence: two aligned
        // word stores (`DmaBuf` is word aligned) keep `.ram_code` small.
        unsafe {
            core::ptr::write_volatile(tx_ptr.cast::<u32>(), 4);
            core::ptr::write_volatile(
                tx_ptr.add(4).cast::<u32>(),
                u32::from_le_bytes([5, super::ack_frame_control(frame_pending), 0, sequence]),
            );
        }
        compiler_fence(Ordering::Release);
        // Timed from the RX-completion anchor, so parsing and the pending
        // lookup run inside it. It covers the TLSR8258's 120 us RX->TX
        // settle and places the ACK at aTurnaroundTime (see
        // `ACK_TURNAROUND_TICKS`).
        let remaining = super::remaining_settle_ticks(
            rx_complete_ticks,
            timer::now_ticks(),
            ACK_TURNAROUND_TICKS,
        );
        if remaining != 0 {
            timer::sleep_ticks(remaining);
        }
        phy::tx_pkt(tx_ptr);
        let sent = timer::wait_until(timer::TICKS_PER_MS, phy::tx_done);
        if sent {
            phy::tx_done_clear();
        }
        phy::set_rx_mode();
        set_rx_armed(true);
        sent
    }

    /// `poll_flag` is ORed into the frame's length byte
    /// ([`ReceivedFrame::acked_without_frame_pending`]).
    fn decode_received_frame(buf: &[u8], poll_flag: u8) -> RawRxOutcome {
        if !frame::packet_length_ok(buf) {
            increment_counter(core::ptr::addr_of_mut!(RX_INVALID_LENGTH_COUNT));
            return RawRxOutcome::InvalidLength;
        }
        if !frame::packet_crc_ok(buf) {
            increment_counter(core::ptr::addr_of_mut!(RX_INVALID_CRC_COUNT));
            return RawRxOutcome::InvalidCrc;
        }
        let dma_len = frame::payload_len(buf) as usize;
        if dma_len < 2 || dma_len - 2 > MAX_MAC_FRAME_LEN {
            increment_counter(core::ptr::addr_of_mut!(RX_INVALID_LENGTH_COUNT));
            return RawRxOutcome::InvalidLength;
        }
        let rssi = frame::packet_rssi(buf);
        let lqi = frame::rssi_to_lqi(rssi);
        let Some(psdu) = frame::mac_psdu(buf) else {
            increment_counter(core::ptr::addr_of_mut!(RX_INVALID_LENGTH_COUNT));
            return RawRxOutcome::InvalidLength;
        };
        let frame_len = dma_len - 2;
        increment_counter(core::ptr::addr_of_mut!(RX_VALID_FRAME_COUNT));
        let mut frame = ReceivedFrame::new(&psdu[..frame_len], lqi, rssi);
        frame.add_poll_flag(poll_flag);
        RawRxOutcome::Frame(frame)
    }

    fn classify_and_report(received: &ReceivedFrame, on_frame: &mut impl FnMut(RxOutcome)) {
        let psdu = received.as_slice();
        if let Some((sequence, frame_pending)) = frame::ack_info(psdu) {
            on_frame(RxOutcome::Ack {
                sequence,
                frame_pending,
            });
            return;
        }
        if let Some(response) = frame::parse_association_response(psdu) {
            on_frame(RxOutcome::AssociationResponse(response));
            return;
        }
        match frame::parse_beacon(psdu) {
            Some(info) => on_frame(RxOutcome::Beacon {
                info,
                len: received.len() as u8,
                lqi: received.lqi,
                rssi: received.rssi,
            }),
            None => on_frame(RxOutcome::NotABeacon {
                len: received.len() as u8,
                lqi: received.lqi,
                rssi: received.rssi,
            }),
        }
    }
}

#[cfg(target_arch = "tc32")]
pub use hw::{
    CsmaStats, RX_WINDOW_TICKS, RxOutcome, TX_TIMEOUT_TICKS, TxOutcome, csma_stats,
    dma_buffers_aligned, handle_irq, init, rx_diagnostics, rx_raw_window_for, rx_window,
    rx_window_for, send_beacon_request, send_mac_frame, set_ack_filter, set_channel,
    set_rx_promiscuous, software_ack_stats,
};

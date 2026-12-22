//! UARTE0 host link with an EasyDMA receive ring and an interrupt-fed
//! transmit ring (`transport-uart`).
//!
//! Receive: EasyDMA writes into a 16 KiB ring of two 8 KiB chunks without
//! ever stopping. `SHORTS.ENDRX_STARTRX` restarts reception at the end of
//! a chunk in hardware; the RXSTARTED interrupt then queues the other
//! chunk as the next `RXD.PTR`. TIMER1, counting `EVENTS_RXDRDY` through
//! PPI channel 0, gives the number of bytes received, so byte `k` of the
//! stream is at `ring[k % RING]`. The reader is told about bytes as soon as
//! they arrive, not at the end of a chunk.
//!
//! * The interrupt has a whole chunk time to queue the next pointer
//!   (82 ms at 1 Mbaud, 711 ms at 115 200); the journal flash windows erase
//!   in 2 ms slices, so it is never that late. If it ever is
//!   (the count shows the active chunk already ended), the mapping can no
//!   longer be trusted: the stream is dropped, reception restarts and the
//!   bytes count as an overrun.
//! * A reader more than [`RX_RING`] bytes behind has lost data: it drops
//!   everything unread and counts an overrun. ZRHP credits keep a
//!   compliant host below `16 x 656` bytes in flight.
//! * With RTS/CTS the UARTE pauses transmission while the host deasserts
//!   CTS; reception never needs to pause (the DMA always has room), so RTS
//!   stays asserted.
//!
//! Transmit: a 4 KiB ring; the interrupt starts one EasyDMA transfer per
//! contiguous run and advances on `ENDTX` by `TXD.AMOUNT`.
//!
//! Ownership: UARTE0, TIMER1 and PPI channel 0 are taken as Embassy
//! singletons; the radio uses TIMER0 and PPI channels 20/26/27, the AT2401C
//! FEM 16..=19, the time driver RTC1.

use core::cell::UnsafeCell;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering, compiler_fence};

use embassy_nrf::gpio::{AnyPin, Pin, Port};
use embassy_nrf::interrupt::Priority;
use embassy_nrf::interrupt::typelevel::{self, Interrupt as _};
use embassy_nrf::peripherals::{PPI_CH0, TIMER1, UARTE0};

/// Receive ring (two chunks).
pub const RX_RING: usize = 2 * RX_CHUNK;
/// One EasyDMA receive transfer.
pub const RX_CHUNK: usize = 8 * 1024;
/// Transmit ring.
pub const TX_RING: usize = 4 * 1024;

const UARTE: usize = 0x4000_2000;
const TASKS_STARTRX: usize = UARTE;
const TASKS_STOPRX: usize = UARTE + 0x004;
const TASKS_STARTTX: usize = UARTE + 0x008;
const TASKS_STOPTX: usize = UARTE + 0x00C;
const EVENTS_RXDRDY: usize = UARTE + 0x108;
const EVENTS_ENDRX: usize = UARTE + 0x110;
const EVENTS_ENDTX: usize = UARTE + 0x120;
const EVENTS_ERROR: usize = UARTE + 0x124;
const EVENTS_RXTO: usize = UARTE + 0x144;
const EVENTS_RXSTARTED: usize = UARTE + 0x14C;
const EVENTS_TXSTOPPED: usize = UARTE + 0x158;
const SHORTS: usize = UARTE + 0x200;
const INTENSET: usize = UARTE + 0x304;
const INTENCLR: usize = UARTE + 0x308;
const ERRORSRC: usize = UARTE + 0x480;
const ENABLE: usize = UARTE + 0x500;
const PSEL_RTS: usize = UARTE + 0x508;
const PSEL_TXD: usize = UARTE + 0x50C;
const PSEL_CTS: usize = UARTE + 0x510;
const PSEL_RXD: usize = UARTE + 0x514;
const BAUDRATE: usize = UARTE + 0x524;
const RXD_PTR: usize = UARTE + 0x534;
const RXD_MAXCNT: usize = UARTE + 0x538;
const TXD_PTR: usize = UARTE + 0x544;
const TXD_MAXCNT: usize = UARTE + 0x548;
const TXD_AMOUNT: usize = UARTE + 0x54C;
const CONFIG: usize = UARTE + 0x56C;

const SHORT_ENDRX_STARTRX: u32 = 1 << 5;
const INT_ENDTX: u32 = 1 << 8;
const INT_ERROR: u32 = 1 << 9;
const INT_RXSTARTED: u32 = 1 << 19;
const ENABLE_UARTE: u32 = 8;
const CONFIG_HWFC: u32 = 1;
const ERRORSRC_OVERRUN: u32 = 1;

const TIMER: usize = 0x4000_9000;
const TIMER_TASKS_START: usize = TIMER;
const TIMER_TASKS_STOP: usize = TIMER + 0x004;
const TIMER_TASKS_COUNT: usize = TIMER + 0x008;
const TIMER_TASKS_CLEAR: usize = TIMER + 0x00C;
const TIMER_TASKS_CAPTURE0: usize = TIMER + 0x040;
const TIMER_TASKS_CAPTURE1: usize = TIMER + 0x044;
const TIMER_INTENCLR: usize = TIMER + 0x308;
const TIMER_MODE: usize = TIMER + 0x504;
const TIMER_BITMODE: usize = TIMER + 0x508;
const TIMER_CC0: usize = TIMER + 0x540;
const TIMER_CC1: usize = TIMER + 0x544;
/// MODE = LowPowerCounter, BITMODE = 32 bit.
const TIMER_MODE_COUNTER: u32 = 2;
const TIMER_BITMODE_32: u32 = 3;

const PPI: usize = 0x4001_F000;
const PPI_CHENSET: usize = PPI + 0x504;
const PPI_CHENCLR: usize = PPI + 0x508;
const PPI_CH0_EEP: usize = PPI + 0x510;
const PPI_CH0_TEP: usize = PPI + 0x514;

/// Bound of the stop handshakes (RXTO, TXSTOPPED), in polls.
const STOP_SPINS: u32 = 200_000;

#[inline(always)]
fn read(address: usize) -> u32 {
    // SAFETY: fixed UARTE0/TIMER1/PPI registers, owned through the
    // singletons `HostUart` holds.
    unsafe { core::ptr::read_volatile(address as *const u32) }
}

#[inline(always)]
fn write(address: usize, value: u32) {
    // SAFETY: as for `read`.
    unsafe { core::ptr::write_volatile(address as *mut u32, value) }
}

/// UARTE `BAUDRATE` register value for `baud` (PS 6.34.10.18). `None` for
/// a rate the product does not support.
pub const fn baudrate_register(baud: u32) -> Option<u32> {
    match baud {
        115_200 => Some(0x01D6_0000),
        230_400 => Some(0x03B0_0000),
        460_800 => Some(0x0740_0000),
        921_600 => Some(0x0F00_0000),
        1_000_000 => Some(0x1000_0000),
        _ => None,
    }
}

#[repr(C, align(4))]
struct Buffers {
    rx: [u8; RX_RING],
    tx: [u8; TX_RING],
}

struct BufferCell(UnsafeCell<Buffers>);

// SAFETY: EasyDMA writes only the receive chunks the interrupt queued; the
// reader copies bytes the count shows complete and re-checks the count
// after the copy. Transmit bytes are written by the owner only into free
// ring space and read by EasyDMA only between `tail` and `head`.
unsafe impl Sync for BufferCell {}

static BUFFERS: BufferCell = BufferCell(UnsafeCell::new(Buffers {
    rx: [0; RX_RING],
    tx: [0; TX_RING],
}));

fn rx_base() -> *mut u8 {
    // SAFETY: projection of the static buffer, no reference created.
    unsafe { (&raw mut (*BUFFERS.0.get()).rx).cast() }
}

fn tx_base() -> *mut u8 {
    // SAFETY: as for `rx_base`.
    unsafe { (&raw mut (*BUFFERS.0.get()).tx).cast() }
}

/// State shared with the interrupt.
struct Shared {
    /// Receive chunks started (RXSTARTED events handled).
    rx_started: AtomicU32,
    /// The interrupt found the active chunk already ended (late pointer).
    rx_desync: AtomicBool,
    /// Bytes ever queued for transmission (owner).
    tx_head: AtomicU32,
    /// Bytes ever transmitted (interrupt).
    tx_tail: AtomicU32,
    /// Length of the EasyDMA transfer in flight, 0 when idle.
    tx_inflight: AtomicU32,
    overruns: AtomicU32,
    line_errors: AtomicU32,
}

static SHARED: Shared = Shared {
    rx_started: AtomicU32::new(0),
    rx_desync: AtomicBool::new(false),
    tx_head: AtomicU32::new(0),
    tx_tail: AtomicU32::new(0),
    tx_inflight: AtomicU32::new(0),
    overruns: AtomicU32::new(0),
    line_errors: AtomicU32::new(0),
};

/// Bytes received so far (TIMER1 count, wrapping).
fn rx_count(capture: usize, cc: usize) -> u32 {
    write(capture, 1);
    read(cc)
}

/// Start the next transmit transfer if idle. Interrupt context, or with the
/// UARTE interrupt masked.
fn kick_tx() {
    if SHARED.tx_inflight.load(Ordering::Relaxed) != 0 {
        return;
    }
    let head = SHARED.tx_head.load(Ordering::Acquire);
    let tail = SHARED.tx_tail.load(Ordering::Relaxed);
    let pending = head.wrapping_sub(tail) as usize;
    if pending == 0 {
        return;
    }
    let offset = tail as usize % TX_RING;
    let len = pending.min(TX_RING - offset);
    SHARED.tx_inflight.store(len as u32, Ordering::Relaxed);
    // SAFETY: in-bounds pointer into the static ring (RAM, EasyDMA-able).
    write(TXD_PTR, unsafe { tx_base().add(offset) } as u32);
    write(TXD_MAXCNT, len as u32);
    write(EVENTS_ENDTX, 0);
    compiler_fence(Ordering::SeqCst);
    write(TASKS_STARTTX, 1);
}

/// UARTE0 interrupt handler of [`HostUart`]. Bind it with
/// `bind_interrupts!(struct Irqs { UARTE0 => HostUartIrq; })`.
pub struct HostUartIrq {
    _private: (),
}

impl typelevel::Handler<typelevel::UARTE0> for HostUartIrq {
    unsafe fn on_interrupt() {
        if read(EVENTS_ERROR) != 0 {
            write(EVENTS_ERROR, 0);
            let source = read(ERRORSRC);
            write(ERRORSRC, source);
            if source & ERRORSRC_OVERRUN != 0 {
                SHARED.overruns.fetch_add(1, Ordering::Relaxed);
            }
            if source & !ERRORSRC_OVERRUN != 0 {
                SHARED.line_errors.fetch_add(1, Ordering::Relaxed);
            }
        }
        if read(EVENTS_RXSTARTED) != 0 {
            write(EVENTS_RXSTARTED, 0);
            let started = SHARED.rx_started.load(Ordering::Relaxed);
            // Chunk `started` is now being written; queue the next one.
            let next = (started.wrapping_add(1) as usize % 2) * RX_CHUNK;
            // SAFETY: in-bounds pointer into the static ring.
            write(RXD_PTR, unsafe { rx_base().add(next) } as u32);
            SHARED
                .rx_started
                .store(started.wrapping_add(1), Ordering::Release);
            // The active chunk must not have ended yet: otherwise the
            // hardware restarted into a stale pointer.
            let count = rx_count(TIMER_TASKS_CAPTURE1, TIMER_CC1);
            let into = count.wrapping_sub(started.wrapping_mul(RX_CHUNK as u32));
            if into >= RX_CHUNK as u32 {
                SHARED.rx_desync.store(true, Ordering::Release);
            }
        }
        if read(EVENTS_ENDTX) != 0 {
            write(EVENTS_ENDTX, 0);
            let sent = read(TXD_AMOUNT);
            SHARED.tx_tail.fetch_add(sent, Ordering::Release);
            SHARED.tx_inflight.store(0, Ordering::Relaxed);
        }
        kick_tx();
    }
}

/// Line configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LineConfig {
    pub baud: u32,
    pub flow_control: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HostUartError {
    /// Not a supported rate.
    Baud,
    /// Transmission in progress; retry.
    Busy,
    /// A stop handshake did not complete.
    Hardware,
    /// RTS/CTS requested on a board that does not wire them.
    FlowControl,
}

/// `PSEL` value of an unconnected signal.
const PSEL_DISCONNECTED: u32 = u32::MAX;

/// The pins of the host link, as the board wires them.
pub struct HostPins {
    pub txd: AnyPin,
    pub rxd: AnyPin,
    /// RTS (out) and CTS (in), where the board wires them.
    pub flow: Option<(AnyPin, AnyPin)>,
}

#[cfg(feature = "dk")]
impl From<crate::board::VcomPins> for HostPins {
    fn from(pins: crate::board::VcomPins) -> Self {
        Self {
            txd: pins.txd.degrade(),
            rxd: pins.rxd.degrade(),
            flow: Some((pins.rts.degrade(), pins.cts.degrade())),
        }
    }
}

#[cfg(feature = "gtw360")]
impl From<crate::board::HostUartPins> for HostPins {
    fn from(pins: crate::board::HostUartPins) -> Self {
        Self {
            txd: pins.txd.degrade(),
            rxd: pins.rxd.degrade(),
            flow: None,
        }
    }
}

/// The host UART (owner side).
pub struct HostUart {
    _uarte: UARTE0,
    _timer: TIMER1,
    _ppi: PPI_CH0,
    line: LineConfig,
    flow_wired: bool,
    /// Bytes consumed by the reader (wrapping, same origin as the count).
    read_total: u32,
}

fn gpio_base(port: Port) -> usize {
    match port {
        Port::Port0 => 0x5000_0000,
        Port::Port1 => 0x5000_0300,
    }
}

/// `PSEL` value and the pin configured as an output idling high, or as a
/// connected input.
fn psel(pin: &impl Pin, output: bool) -> u32 {
    let base = gpio_base(pin.port());
    let index = usize::from(pin.pin());
    if output {
        write(base + 0x508, 1 << index); // OUTSET
        write(base + 0x700 + 4 * index, 1); // DIR = output, input disconnected
    } else {
        write(base + 0x700 + 4 * index, 0); // DIR = input, connected, no pull
    }
    u32::from(pin.pin()) | ((pin.port() as u32) << 5)
}

impl HostUart {
    /// Configure UARTE0 on `pins` (RTS/CTS used when `line.flow_control`;
    /// without them no other pin is touched), start reception and enable
    /// the interrupt at
    /// [`Priority::P3`] (below the radio and the time driver).
    pub fn new(
        uarte: UARTE0,
        timer: TIMER1,
        ppi: PPI_CH0,
        _irq: impl typelevel::Binding<typelevel::UARTE0, HostUartIrq>,
        pins: HostPins,
        line: LineConfig,
    ) -> Result<Self, HostUartError> {
        let baud = baudrate_register(line.baud).ok_or(HostUartError::Baud)?;
        if line.flow_control && pins.flow.is_none() {
            return Err(HostUartError::FlowControl);
        }
        typelevel::UARTE0::disable();
        write(ENABLE, 0);
        write(INTENCLR, u32::MAX);
        write(PSEL_TXD, psel(&pins.txd, true));
        write(PSEL_RXD, psel(&pins.rxd, false));
        let (rts, cts) = match &pins.flow {
            Some((rts, cts)) => (psel(rts, true), psel(cts, false)),
            None => (PSEL_DISCONNECTED, PSEL_DISCONNECTED),
        };
        write(PSEL_RTS, rts);
        write(PSEL_CTS, cts);
        write(BAUDRATE, baud);
        write(CONFIG, if line.flow_control { CONFIG_HWFC } else { 0 });

        write(TIMER_TASKS_STOP, 1);
        write(TIMER_INTENCLR, u32::MAX);
        write(TIMER_MODE, TIMER_MODE_COUNTER);
        write(TIMER_BITMODE, TIMER_BITMODE_32);
        write(PPI_CHENCLR, 1);
        write(PPI_CH0_EEP, EVENTS_RXDRDY as u32);
        write(PPI_CH0_TEP, TIMER_TASKS_COUNT as u32);
        write(PPI_CHENSET, 1);

        let mut uart = Self {
            _uarte: uarte,
            _timer: timer,
            _ppi: ppi,
            line,
            flow_wired: pins.flow.is_some(),
            read_total: 0,
        };
        write(ENABLE, ENABLE_UARTE);
        uart.start_rx();
        write(INTENSET, INT_RXSTARTED | INT_ENDTX | INT_ERROR);
        typelevel::UARTE0::set_priority(Priority::P3);
        typelevel::UARTE0::unpend();
        // SAFETY: the handler is bound through `_irq` and only touches the
        // state initialised above.
        unsafe { typelevel::UARTE0::enable() };
        Ok(uart)
    }

    /// Start reception at chunk 0 with a cleared count. The UARTE
    /// interrupt must be off or masked, and reception stopped.
    fn start_rx(&mut self) {
        write(TIMER_TASKS_STOP, 1);
        write(TIMER_TASKS_CLEAR, 1);
        write(TIMER_TASKS_START, 1);
        SHARED.rx_started.store(0, Ordering::Relaxed);
        SHARED.rx_desync.store(false, Ordering::Relaxed);
        self.read_total = 0;
        write(RXD_PTR, rx_base() as u32);
        write(RXD_MAXCNT, RX_CHUNK as u32);
        write(EVENTS_RXSTARTED, 0);
        write(EVENTS_ENDRX, 0);
        write(EVENTS_RXTO, 0);
        write(SHORTS, SHORT_ENDRX_STARTRX);
        compiler_fence(Ordering::SeqCst);
        write(TASKS_STARTRX, 1);
    }

    /// Stop reception (bounded). The UARTE interrupt must be off.
    fn stop_rx() -> Result<(), HostUartError> {
        write(SHORTS, 0);
        write(EVENTS_RXTO, 0);
        write(TASKS_STOPRX, 1);
        for _ in 0..STOP_SPINS {
            if read(EVENTS_RXTO) != 0 {
                write(EVENTS_RXTO, 0);
                compiler_fence(Ordering::SeqCst);
                return Ok(());
            }
        }
        Err(HostUartError::Hardware)
    }

    /// Drop everything received and restart reception (desync recovery and
    /// line reconfiguration).
    fn restart_rx(&mut self) -> Result<(), HostUartError> {
        typelevel::UARTE0::disable();
        let stopped = Self::stop_rx();
        self.start_rx();
        typelevel::UARTE0::unpend();
        // SAFETY: as in `new`.
        unsafe { typelevel::UARTE0::enable() };
        stopped
    }

    /// Move received bytes into `buf`; 0 when none. Never blocks.
    pub fn read(&mut self, buf: &mut [u8]) -> usize {
        if SHARED.rx_desync.load(Ordering::Acquire) {
            SHARED.overruns.fetch_add(1, Ordering::Relaxed);
            let _ = self.restart_rx();
            return 0;
        }
        let total = rx_count(TIMER_TASKS_CAPTURE0, TIMER_CC0);
        let available = total.wrapping_sub(self.read_total) as usize;
        if available > RX_RING {
            SHARED.overruns.fetch_add(1, Ordering::Relaxed);
            self.read_total = total;
            return 0;
        }
        let take = available.min(buf.len());
        if take == 0 {
            return 0;
        }
        let start = self.read_total as usize % RX_RING;
        let first = take.min(RX_RING - start);
        compiler_fence(Ordering::SeqCst);
        // SAFETY: `start + first <= RX_RING` and `take - first <= start`;
        // the bytes are complete (counted) and re-validated below.
        unsafe {
            core::ptr::copy_nonoverlapping(rx_base().add(start), buf.as_mut_ptr(), first);
            core::ptr::copy_nonoverlapping(rx_base(), buf.as_mut_ptr().add(first), take - first);
        }
        compiler_fence(Ordering::SeqCst);
        // The DMA may have lapped the reader during the copy.
        let after = rx_count(TIMER_TASKS_CAPTURE0, TIMER_CC0);
        if after.wrapping_sub(self.read_total) as usize > RX_RING {
            SHARED.overruns.fetch_add(1, Ordering::Relaxed);
            self.read_total = after;
            return 0;
        }
        self.read_total = self.read_total.wrapping_add(take as u32);
        take
    }

    /// Queue as many bytes as fit; 0 when the ring is full. Never blocks.
    pub fn try_write(&mut self, data: &[u8]) -> usize {
        let head = SHARED.tx_head.load(Ordering::Relaxed);
        let tail = SHARED.tx_tail.load(Ordering::Acquire);
        let free = TX_RING - head.wrapping_sub(tail) as usize;
        let take = data.len().min(free);
        if take == 0 {
            return 0;
        }
        let start = head as usize % TX_RING;
        let first = take.min(TX_RING - start);
        // SAFETY: free ring space (not between `tail` and `head`), in
        // bounds as for `read`.
        unsafe {
            core::ptr::copy_nonoverlapping(data.as_ptr(), tx_base().add(start), first);
            core::ptr::copy_nonoverlapping(data.as_ptr().add(first), tx_base(), take - first);
        }
        SHARED
            .tx_head
            .store(head.wrapping_add(take as u32), Ordering::Release);
        // Let the interrupt start the transfer.
        typelevel::UARTE0::pend();
        take
    }

    /// Bytes queued and not yet sent.
    pub fn tx_pending(&self) -> usize {
        let head = SHARED.tx_head.load(Ordering::Relaxed);
        let tail = SHARED.tx_tail.load(Ordering::Acquire);
        head.wrapping_sub(tail) as usize
    }

    /// Nothing queued and the transmitter idle.
    pub fn tx_idle(&self) -> bool {
        self.tx_pending() == 0 && SHARED.tx_inflight.load(Ordering::Acquire) == 0
    }

    pub fn rx_overruns(&self) -> u32 {
        SHARED.overruns.load(Ordering::Relaxed)
    }

    pub fn rx_line_errors(&self) -> u32 {
        SHARED.line_errors.load(Ordering::Relaxed)
    }

    pub fn line(&self) -> LineConfig {
        self.line
    }

    /// Change rate and flow control. Refused while bytes are queued;
    /// whatever was received and not read is dropped.
    pub fn set_line(&mut self, line: LineConfig) -> Result<(), HostUartError> {
        let baud = baudrate_register(line.baud).ok_or(HostUartError::Baud)?;
        if line.flow_control && !self.flow_wired {
            return Err(HostUartError::FlowControl);
        }
        if !self.tx_idle() {
            return Err(HostUartError::Busy);
        }
        typelevel::UARTE0::disable();
        let stopped = Self::stop_rx();
        write(EVENTS_TXSTOPPED, 0);
        write(TASKS_STOPTX, 1);
        let mut spins = 0;
        while read(EVENTS_TXSTOPPED) == 0 && spins < STOP_SPINS {
            spins += 1;
        }
        write(ENABLE, 0);
        write(BAUDRATE, baud);
        write(CONFIG, if line.flow_control { CONFIG_HWFC } else { 0 });
        write(ENABLE, ENABLE_UARTE);
        self.line = line;
        self.start_rx();
        typelevel::UARTE0::unpend();
        // SAFETY: as in `new`.
        unsafe { typelevel::UARTE0::enable() };
        stopped
    }
}

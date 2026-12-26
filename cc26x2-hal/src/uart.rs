//! UART0 (PL011-compatible, `inc/hw_uart.h`, driverlib `uart.c`).
//!
//! Transmit is a blocking FIFO write (log output and host frames). Receive
//! is interrupt driven into a bounded single-producer/single-consumer ring
//! ([`RX_RING_LEN`] bytes); [`Uart0::read`] drains it. The `UART0_COMB`
//! interrupt handler is defined here; overruns of the hardware FIFO or the
//! ring are counted, never silently ignored.

use core::sync::atomic::{AtomicU8, AtomicU16, AtomicU32, Ordering};

use crate::gpio::{self, Dio, Pull};
use crate::mmio::{self, UART0_BASE};
use crate::prcm::{self, Domain, Gate};

const DR: u32 = UART0_BASE;
const RSR_ECR: u32 = UART0_BASE + 0x04;
const FR: u32 = UART0_BASE + 0x18;
const IBRD: u32 = UART0_BASE + 0x24;
const FBRD: u32 = UART0_BASE + 0x28;
const LCRH: u32 = UART0_BASE + 0x2C;
const CTL: u32 = UART0_BASE + 0x30;
const IFLS: u32 = UART0_BASE + 0x34;
const IMSC: u32 = UART0_BASE + 0x38;
const MIS: u32 = UART0_BASE + 0x40;
const ICR: u32 = UART0_BASE + 0x44;

const FR_TXFE: u32 = 1 << 7;
const FR_TXFF: u32 = 1 << 5;
const FR_RXFE: u32 = 1 << 4;
const FR_BUSY: u32 = 1 << 3;
const LCRH_WLEN8: u32 = 0x60;
const LCRH_FEN: u32 = 1 << 4;
const CTL_UARTEN: u32 = 1 << 0;
const CTL_TXE: u32 = 1 << 8;
const CTL_RXE: u32 = 1 << 9;
const CTL_RTSEN: u32 = 1 << 14;
const CTL_CTSEN: u32 = 1 << 15;
/// RX, RX timeout and overrun interrupts.
const INT_RX: u32 = (1 << 4) | (1 << 6) | (1 << 10);
/// TX FIFO level interrupt.
const INT_TX: u32 = 1 << 5;
/// `DR` framing, parity and break error bits.
const DR_ERRORS: u32 = 0x7 << 8;

/// Receive ring capacity. The `uart-host-rings` feature sizes it for a host
/// link without flow control (ZRHP NCP): a full window of 8 frames of 656
/// encoded bytes. Logging-only images keep 1 KiB.
#[cfg(feature = "uart-host-rings")]
pub const RX_RING_LEN: usize = 8 * 656;
/// Receive ring capacity.
#[cfg(not(feature = "uart-host-rings"))]
pub const RX_RING_LEN: usize = 1024;
/// Transmit ring capacity for [`Uart0::try_write`].
#[cfg(feature = "uart-host-rings")]
pub const TX_RING_LEN: usize = 2048;
/// Transmit ring capacity for [`Uart0::try_write`].
#[cfg(not(feature = "uart-host-rings"))]
pub const TX_RING_LEN: usize = 64;

/// Ownership token for UART0.
pub struct Uart0Token(pub(crate) ());

/// Pin assignment for UART0.
pub struct Uart0Pins {
    pub tx: Dio,
    pub rx: Option<Dio>,
    /// RTS/CTS hardware flow control, when the board wires both.
    pub flow: Option<(Dio, Dio)>,
}

/// Line configuration error.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum UartError {
    /// The divisor is out of range for the 48 MHz UART clock.
    Baud,
    /// The SERIAL power domain did not come up.
    Power,
    /// The transmit ring did not drain (rate change refused; retry).
    Busy,
}

/// Divisors for `baud` at `clock` (driverlib `UARTConfigSetExpClk`).
pub const fn divisors(clock: u32, baud: u32) -> Option<(u32, u32)> {
    if baud == 0 || baud > clock / 16 {
        return None;
    }
    let div = (clock as u64 * 8 / baud as u64).div_ceil(2);
    let ibrd = (div / 64) as u32;
    if ibrd == 0 || ibrd > 0xFFFF {
        return None;
    }
    Some((ibrd, (div % 64) as u32))
}

/// UART0 driver.
pub struct Uart0 {
    _pins: Uart0Pins,
    baud: u32,
}

impl Uart0 {
    /// Power the SERIAL domain, mux the pins and start 8N1 at `baud`.
    pub fn new(_token: Uart0Token, pins: Uart0Pins, baud: u32) -> Result<Self, UartError> {
        let (ibrd, fbrd) = divisors(crate::MCU_CLOCK_HZ, baud).ok_or(UartError::Baud)?;
        if !prcm::is_on(Domain::Serial) && !prcm::power_on(Domain::Serial) {
            return Err(UartError::Power);
        }
        prcm::enable(Gate::Uart0);
        prcm::load();

        pins.tx.configure(gpio::PORT_UART0_TX, false, Pull::None);
        if let Some(rx) = &pins.rx {
            rx.configure(gpio::PORT_UART0_RX, true, Pull::Up);
        }
        if let Some((rts, cts)) = &pins.flow {
            rts.configure(gpio::PORT_UART0_RTS, false, Pull::None);
            cts.configure(gpio::PORT_UART0_CTS, true, Pull::None);
        }

        mmio::write(CTL, 0);
        mmio::write(IBRD, ibrd);
        mmio::write(FBRD, fbrd);
        mmio::write(LCRH, LCRH_WLEN8 | LCRH_FEN);
        // RX FIFO interrupt at 1/2 full; the timeout interrupt flushes the rest.
        mmio::write(IFLS, 2 << 3 | 2);
        mmio::write(ICR, 0x7F2);
        let mut ctl = CTL_UARTEN | CTL_TXE;
        if pins.rx.is_some() {
            ctl |= CTL_RXE;
        }
        if pins.flow.is_some() {
            ctl |= CTL_RTSEN | CTL_CTSEN;
        }
        mmio::write(CTL, ctl);
        Ok(Self { _pins: pins, baud })
    }

    pub const fn baud(&self) -> u32 {
        self.baud
    }

    /// Change the line rate after draining the transmitter
    /// (ZRHP `SYS_SET_UART`).
    pub fn set_baud(&mut self, baud: u32) -> Result<(), UartError> {
        let (ibrd, fbrd) = divisors(crate::MCU_CLOCK_HZ, baud).ok_or(UartError::Baud)?;
        // Bytes queued by `try_write` leave at the old rate first.
        if !prcm::wait(|| TX_RING.is_empty()) {
            return Err(UartError::Busy);
        }
        self.flush();
        let ctl = mmio::read(CTL);
        mmio::write(CTL, ctl & !CTL_UARTEN);
        mmio::write(IBRD, ibrd);
        mmio::write(FBRD, fbrd);
        mmio::write(LCRH, LCRH_WLEN8 | LCRH_FEN);
        mmio::write(CTL, ctl);
        self.baud = baud;
        Ok(())
    }

    /// Blocking write of `bytes`.
    pub fn write(&mut self, bytes: &[u8]) {
        write_blocking(bytes);
    }

    /// Wait until the last bit has left the shift register.
    pub fn flush(&mut self) {
        prcm::wait(|| mmio::read(FR) & (FR_TXFE | FR_BUSY) == FR_TXFE);
    }

    /// Unmask the RX interrupts that fill the ring.
    pub fn enable_rx_interrupt(&mut self) {
        mmio::modify(IMSC, 0, INT_RX);
        #[cfg(all(target_arch = "arm", target_os = "none"))]
        unsafe {
            cortex_m::peripheral::NVIC::unmask(crate::vectors::Interrupt::UART0_COMB)
        };
    }

    /// Queue as much of `data` as fits in the transmit ring without
    /// blocking; the `UART0_COMB` interrupt feeds the FIFO. Returns the
    /// number of bytes accepted (0 when the ring is full). Do not mix with
    /// [`Uart0::write`] while bytes are queued.
    pub fn try_write(&mut self, data: &[u8]) -> usize {
        let mut n = 0;
        for &b in data {
            if !TX_RING.push(b) {
                break;
            }
            n += 1;
        }
        if n > 0 {
            cortex_m_free(|| {
                fill_fifo();
                if !TX_RING.is_empty() {
                    mmio::modify(IMSC, 0, INT_TX);
                }
            });
        }
        n
    }

    /// Nothing queued in the transmit ring.
    pub fn tx_idle(&self) -> bool {
        TX_RING.is_empty()
    }

    /// Bytes waiting in the transmit ring (not counting the 32-byte FIFO).
    pub fn tx_pending(&self) -> usize {
        TX_RING.len()
    }

    /// Move received bytes from the ring into `out`; returns the count.
    pub fn read(&mut self, out: &mut [u8]) -> usize {
        RING.pop(out)
    }

    /// Bytes lost to hardware FIFO overruns or a full ring.
    pub fn rx_overruns(&self) -> u32 {
        RX_OVERRUNS.load(Ordering::Relaxed)
    }

    /// Received bytes dropped for a framing, parity or break error since
    /// boot (wrapping).
    pub fn rx_line_errors(&self) -> u32 {
        RX_LINE_ERRORS.load(Ordering::Relaxed)
    }
}

/// Blocking FIFO write usable before a [`Uart0`] exists (panic/log path).
pub fn write_blocking(bytes: &[u8]) {
    for &b in bytes {
        while mmio::read(FR) & FR_TXFF != 0 {
            core::hint::spin_loop();
        }
        mmio::write(DR, u32::from(b));
    }
}

/// Wait (bounded) until UART0 has shifted out everything queued.
pub fn flush_blocking() {
    prcm::wait(|| mmio::read(FR) & (FR_TXFE | FR_BUSY) == FR_TXFE);
}

static RX_OVERRUNS: AtomicU32 = AtomicU32::new(0);
static RX_LINE_ERRORS: AtomicU32 = AtomicU32::new(0);
static RING: Ring<RX_RING_LEN> = Ring::new();
static TX_RING: Ring<TX_RING_LEN> = Ring::new();

fn cortex_m_free(f: impl FnOnce()) {
    #[cfg(all(target_arch = "arm", target_os = "none"))]
    cortex_m::interrupt::free(|_| f());
    #[cfg(not(all(target_arch = "arm", target_os = "none")))]
    f();
}

/// Move queued bytes into the TX FIFO while it has room.
fn fill_fifo() {
    let mut byte = [0u8; 1];
    while mmio::read(FR) & FR_TXFF == 0 && TX_RING.pop(&mut byte) == 1 {
        mmio::write(DR, u32::from(byte[0]));
    }
}

/// Single-producer/single-consumer byte ring of any capacity.
///
/// `head` and `tail` count modulo `2 * N`: equal indices are an empty ring,
/// indices `N` apart a full one, and all `N` bytes are usable.
struct Ring<const N: usize> {
    buf: [AtomicU8; N],
    head: AtomicU16,
    tail: AtomicU16,
}

impl<const N: usize> Ring<N> {
    const VALID: () = assert!(N > 0 && N <= 32768);

    const fn new() -> Self {
        let () = Self::VALID;
        Self {
            buf: [const { AtomicU8::new(0) }; N],
            head: AtomicU16::new(0),
            tail: AtomicU16::new(0),
        }
    }

    /// The index after `index`.
    fn next(index: u16) -> u16 {
        if usize::from(index) == 2 * N - 1 {
            0
        } else {
            index + 1
        }
    }

    /// The buffer slot of `index`.
    fn slot(index: u16) -> usize {
        let index = usize::from(index);
        if index < N { index } else { index - N }
    }

    /// Bytes between `tail` and `head`.
    fn distance(head: u16, tail: u16) -> usize {
        let (head, tail) = (usize::from(head), usize::from(tail));
        if head >= tail {
            head - tail
        } else {
            head + 2 * N - tail
        }
    }

    fn is_empty(&self) -> bool {
        self.head.load(Ordering::Acquire) == self.tail.load(Ordering::Acquire)
    }

    fn len(&self) -> usize {
        let head = self.head.load(Ordering::Acquire);
        Self::distance(head, self.tail.load(Ordering::Acquire))
    }

    /// Producer.
    fn push(&self, byte: u8) -> bool {
        let head = self.head.load(Ordering::Relaxed);
        let tail = self.tail.load(Ordering::Acquire);
        if Self::distance(head, tail) >= N {
            return false;
        }
        self.buf[Self::slot(head)].store(byte, Ordering::Relaxed);
        self.head.store(Self::next(head), Ordering::Release);
        true
    }

    /// Consumer.
    fn pop(&self, out: &mut [u8]) -> usize {
        let head = self.head.load(Ordering::Acquire);
        let mut tail = self.tail.load(Ordering::Relaxed);
        let mut n = 0;
        while tail != head && n < out.len() {
            out[n] = self.buf[Self::slot(tail)].load(Ordering::Relaxed);
            tail = Self::next(tail);
            n += 1;
        }
        self.tail.store(tail, Ordering::Release);
        n
    }
}

/// UART0 combined interrupt: drain the RX FIFO into the ring and refill
/// the TX FIFO from the transmit ring.
#[cfg(all(target_arch = "arm", target_os = "none"))]
#[unsafe(no_mangle)]
extern "C" fn UART0_COMB() {
    let mis = mmio::read(MIS);
    mmio::write(ICR, mis);
    if mis & (1 << 10) != 0 {
        RX_OVERRUNS.fetch_add(1, Ordering::Relaxed);
        mmio::write(RSR_ECR, 0);
    }
    while mmio::read(FR) & FR_RXFE == 0 {
        let word = mmio::read(DR);
        // Framing, parity or break error: the byte is not data.
        if word & DR_ERRORS != 0 {
            RX_LINE_ERRORS.fetch_add(1, Ordering::Relaxed);
            continue;
        }
        if !RING.push((word & 0xFF) as u8) {
            RX_OVERRUNS.fetch_add(1, Ordering::Relaxed);
        }
    }
    fill_fifo();
    if TX_RING.is_empty() {
        mmio::modify(IMSC, INT_TX, 0);
    }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;

    #[test]
    fn divisors_match_driverlib() {
        // 115200 at 48 MHz: 26.0417 -> IBRD 26, FBRD 3.
        assert_eq!(divisors(48_000_000, 115_200), Some((26, 3)));
        // 460800: 6.5104 -> 6, 33.
        assert_eq!(divisors(48_000_000, 460_800), Some((6, 33)));
        // 921600: 3.2552 -> 3, 16.
        assert_eq!(divisors(48_000_000, 921_600), Some((3, 16)));
        assert_eq!(divisors(48_000_000, 0), None);
        assert_eq!(divisors(48_000_000, 4_000_000), None);
    }

    #[test]
    fn ring_is_bounded_and_ordered() {
        let ring = Ring::<RX_RING_LEN>::new();
        for i in 0..RX_RING_LEN {
            assert!(ring.push(i as u8));
        }
        assert!(!ring.push(0xAA));
        let mut out = [0u8; 4];
        assert_eq!(ring.pop(&mut out), 4);
        assert_eq!(out, [0, 1, 2, 3]);
        assert!(ring.push(0xAA));
    }

    /// Fill to `level` with the indices at `start`, check every state on the
    /// way, and drain in reads of `chunk` bytes.
    fn fill_and_drain<const N: usize>(start: usize, level: usize, chunk: usize) {
        let ring = Ring::<N>::new();
        ring.head.store(start as u16, Ordering::Relaxed);
        ring.tail.store(start as u16, Ordering::Relaxed);
        let value = |i: usize| (start + i * 7) as u8;
        assert!(ring.is_empty());
        for i in 0..level {
            assert_eq!(ring.len(), i);
            assert!(ring.push(value(i)), "start {start}, byte {i} of {N}");
            assert!(!ring.is_empty());
        }
        assert_eq!(ring.len(), level);
        if level == N {
            assert!(!ring.push(0xEE), "a full ring takes no byte");
            assert_eq!(ring.len(), N);
        }
        let mut out = [0u8; 97];
        let mut read = 0;
        while read < level {
            let n = ring.pop(&mut out[..chunk]);
            assert_eq!(n, chunk.min(level - read));
            for (i, &byte) in out[..n].iter().enumerate() {
                assert_eq!(byte, value(read + i), "start {start}, level {level}");
            }
            read += n;
            assert_eq!(ring.len(), level - read);
        }
        assert!(ring.is_empty());
        assert_eq!(ring.pop(&mut out), 0);
        let end = (start + level) % (2 * N);
        assert_eq!(usize::from(ring.head.load(Ordering::Relaxed)), end);
        assert_eq!(usize::from(ring.tail.load(Ordering::Relaxed)), end);
    }

    #[test]
    fn small_rings_work_at_every_index_and_fill_level() {
        fn every<const N: usize>() {
            for start in 0..2 * N {
                for level in 0..=N {
                    for chunk in 1..=N + 1 {
                        fill_and_drain::<N>(start, level, chunk);
                    }
                }
            }
        }
        every::<1>();
        every::<2>();
        every::<7>();
        every::<16>();
        every::<41>();
    }

    #[test]
    fn the_receive_ring_works_at_every_fill_level_and_across_both_wraps() {
        const N: usize = RX_RING_LEN;
        for level in 0..=N {
            fill_and_drain::<N>((level * 13) % (2 * N), level, 97);
        }
        for start in [0, 1, N - 1, N, N + 1, 2 * N - 1] {
            for level in [0, 1, N - 1, N] {
                fill_and_drain::<N>(start, level, 97);
            }
        }
    }

    /// The largest ring: its last index is the last `u16`.
    #[test]
    fn the_index_arithmetic_holds_for_the_largest_ring() {
        const N: usize = 32768;
        type Largest = Ring<N>;
        assert_eq!(Largest::next(u16::MAX), 0);
        assert_eq!(Largest::slot(u16::MAX), N - 1);
        assert_eq!(Largest::distance(0, u16::MAX), 1);
        assert_eq!(Largest::distance(u16::MAX, u16::MAX - N as u16), N);
        assert_eq!(Largest::distance(0, N as u16), N);
    }

    /// The interrupt fills while the main loop drains.
    #[test]
    fn producer_and_consumer_run_at_the_same_time() {
        const TOTAL: usize = 200_000;
        static SHARED: Ring<41> = Ring::new();
        static STOP: AtomicU8 = AtomicU8::new(0);
        /// Ends the producer when a failed check ends the consumer.
        struct StopProducer;
        impl Drop for StopProducer {
            fn drop(&mut self) {
                STOP.store(1, Ordering::Relaxed);
            }
        }
        std::thread::scope(|scope| {
            let _stop = StopProducer;
            scope.spawn(|| {
                for i in 0..TOTAL {
                    while !SHARED.push((i % 251) as u8) {
                        if STOP.load(Ordering::Relaxed) != 0 {
                            return;
                        }
                        std::thread::yield_now();
                    }
                }
            });
            let mut out = [0u8; 16];
            let mut read = 0;
            while read < TOTAL {
                let n = SHARED.pop(&mut out);
                for &byte in &out[..n] {
                    assert_eq!(byte, (read % 251) as u8);
                    read += 1;
                }
                if n == 0 {
                    std::thread::yield_now();
                }
            }
        });
        assert!(SHARED.is_empty());
    }
}

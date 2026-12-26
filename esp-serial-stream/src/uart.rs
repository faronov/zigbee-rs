//! Non-blocking byte stream over a UART, with the receive path in DMA.
//!
//! The ZRHP transports without hardware flow control (the Thread Border
//! Router board's 460 800 baud S3↔H2 link) need a receiver that keeps
//! running while the CPU is stalled: flash erase and write run inside a
//! critical section with every interrupt masked, for tens to hundreds of
//! milliseconds, far longer than the 128-byte UART FIFO lasts. An interrupt
//! handler — IRAM-resident or not — cannot run then, so the receive path is
//! UHCI + GDMA into a [`DmaRxStreamBuf`]: the DMA engine fills internal SRAM
//! on its own and the main loop drains it later.
//!
//! * **Receive.** One long-lived UHCI receive transfer over
//!   [`UART_RX_DESCRIPTORS`] descriptors of [`UART_RX_CHUNK`] bytes. UHCI
//!   closes a descriptor at UART idle, so bytes become visible within one
//!   idle period. A small frame uses a whole descriptor, which is why there
//!   are many small ones. Every idle EOF raises the channel's "done"
//!   (`in_suc_eof`) flag, so that flag says nothing about the stream; only
//!   `in_dscr_empty`/`in_dscr_err` (every descriptor full, or a broken
//!   chain) stop the DMA. Then the UART FIFO overflows; the stream counts
//!   `rx_overflow`, restarts the transfer and lets the ARQ above recover
//!   the lost frames.
//! * **Line errors.** Framing, parity and glitch errors and FIFO overflows
//!   are polled from the UART and counted; the protocol above treats each as
//!   a corrupted frame.
//! * **Transmit.** UHCI + GDMA from a [`UART_TX_BUFFER`]-byte buffer:
//!   [`UartDmaStream::write`] copies into the idle buffer and starts a
//!   transfer, and returns 0 while one is running. Nothing waits for the
//!   FIFO to drain.
//!
//! With RTS/CTS the same paths apply; hardware flow control only pauses a
//! frame, the ring never has to absorb a stall.
//!
//! * **Receive notification.** The receive channel's GDMA "successful EOF"
//!   interrupt (a descriptor closed at UART idle: a burst from the host has
//!   landed) calls [`crate::set_rx_notify`]'s function. The handler only
//!   clears that flag; the stream's own polling of the stop flags is
//!   unchanged. During a flash stall with interrupts masked it runs once
//!   they are unmasked.

use esp_hal::Blocking;
use esp_hal::dma::DmaChannelFor;
use esp_hal::dma::{DmaDescriptor, DmaRxStreamBuf, DmaTxBuf};
use esp_hal::peripherals::UHCI0;
use esp_hal::uart::uhci::{self, AnyUhci, Uhci, UhciDmaRxTransfer, UhciDmaTxTransfer, UhciTx};
use esp_hal::uart::{self, CtsConfig, HwFlowControl, RtsConfig, Uart};

/// Receive buffer per descriptor.
pub const UART_RX_CHUNK: usize = 128;
/// Receive descriptors: 16 KiB in total, at least `rx_window × 656` bytes
/// for a 16-frame window, in chunks small enough that a burst of short
/// frames does not exhaust them during a flash stall.
pub const UART_RX_DESCRIPTORS: usize = 128;
/// Transmit buffer (one DMA transfer).
pub const UART_TX_BUFFER: usize = 1024;
/// RTS asserts (receiver full) at this RX FIFO level when flow control is on.
const RTS_THRESHOLD: u8 = 96;

/// Static memory for one [`UartDmaStream`]; place it in a `static`.
pub struct UartDmaMemory {
    rx_descriptors: [DmaDescriptor; UART_RX_DESCRIPTORS],
    rx: [u8; UART_RX_CHUNK * UART_RX_DESCRIPTORS],
    tx_descriptors: [DmaDescriptor; 1],
    tx: [u8; UART_TX_BUFFER],
}

impl Default for UartDmaMemory {
    fn default() -> Self {
        Self::new()
    }
}

impl UartDmaMemory {
    pub const fn new() -> Self {
        Self {
            rx_descriptors: [DmaDescriptor::EMPTY; UART_RX_DESCRIPTORS],
            rx: [0; UART_RX_CHUNK * UART_RX_DESCRIPTORS],
            tx_descriptors: [DmaDescriptor::EMPTY; 1],
            tx: [0; UART_TX_BUFFER],
        }
    }
}

/// UART line settings the stream applies.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LineConfig {
    pub baud: u32,
    /// RTS/CTS hardware flow control (only if the board wires both lines).
    pub flow_control: bool,
}

/// Driver counters (saturating).
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct UartCounters {
    pub rx_bytes: u32,
    pub tx_bytes: u32,
    /// Framing, parity or glitch errors.
    pub rx_line_errors: u32,
    /// UART FIFO overflows and DMA restarts (bytes lost).
    pub rx_overflow: u32,
    pub tx_transfers: u32,
    /// Transfers the DMA refused to start (the bytes were not taken).
    pub tx_refused: u32,
    /// Transfers that ended (DMA done and the UART transmitter idle).
    pub tx_completed: u32,
}

/// Which UART the stream drives (for polling its line-error flags while
/// the DMA owns the receiver).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UartPort {
    Uart0,
    Uart1,
}

/// Errors of [`UartDmaStream::new`] and [`UartDmaStream::set_line`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UartStreamError {
    Config,
    Dma,
    /// A transmit transfer is still running; retry when idle.
    Busy,
}

enum Tx {
    Idle(UhciTx<'static, Blocking>, DmaTxBuf),
    Busy(UhciDmaTxTransfer<'static, Blocking, DmaTxBuf>),
    Lost,
}

/// The UART byte stream (UHCI GDMA in both directions).
pub struct UartDmaStream {
    rx: Option<UhciDmaRxTransfer<'static, Blocking, DmaRxStreamBuf>>,
    tx: Tx,
    port: UartPort,
    dma_channel: usize,
    line: LineConfig,
    counters: UartCounters,
    pending_line_faults: u32,
    /// Of `pending_line_faults`, FIFO overflows and DMA restarts.
    pending_overruns: u32,
}

impl UartDmaStream {
    /// Start the stream on a configured `uart` (pins already routed);
    /// `port` must name the same UART instance and `dma_channel` the GDMA
    /// channel number of `dma` (its receive-stop flags are polled).
    pub fn new(
        uart: Uart<'static, Blocking>,
        port: UartPort,
        uhci0: UHCI0<'static>,
        dma: impl DmaChannelFor<AnyUhci<'static>>,
        dma_channel: u8,
        memory: &'static mut UartDmaMemory,
        line: LineConfig,
    ) -> Result<Self, UartStreamError> {
        let mut uhci = Uhci::new(uart, uhci0, dma);
        uhci.set_uart_config(&uart_config(line))
            .map_err(|_| UartStreamError::Config)?;
        set_idle_rts(port, line.flow_control);
        // A descriptor closes on UART idle (`idle_eof`) or after a chunk.
        uhci.apply_rx_config(&uhci::RxConfig::default().with_chunk_limit(UART_RX_CHUNK as u16))
            .map_err(|_| UartStreamError::Config)?;
        uhci.apply_tx_config(
            &uhci::TxConfig::default()
                .with_idle_eof(true)
                .with_len_eof(true),
        )
        .map_err(|_| UartStreamError::Config)?;
        let (rx, tx) = uhci.split();
        let rx_buf = DmaRxStreamBuf::new(&mut memory.rx_descriptors, &mut memory.rx)
            .map_err(|_| UartStreamError::Dma)?;
        let tx_buf = DmaTxBuf::new(&mut memory.tx_descriptors, &mut memory.tx)
            .map_err(|_| UartStreamError::Dma)?;
        let rx = rx.read(rx_buf).map_err(|_| UartStreamError::Dma)?;
        listen_rx_eof(usize::from(dma_channel));
        Ok(Self {
            rx: Some(rx),
            tx: Tx::Idle(tx, tx_buf),
            port,
            dma_channel: usize::from(dma_channel),
            line,
            counters: UartCounters::default(),
            pending_line_faults: 0,
            pending_overruns: 0,
        })
    }

    /// Current line settings.
    pub fn line(&self) -> LineConfig {
        self.line
    }

    /// Received bytes are waiting.
    pub fn read_ready(&mut self) -> bool {
        self.service_rx();
        self.rx
            .as_ref()
            .is_some_and(|transfer| transfer.available_bytes() > 0)
    }

    /// Move received bytes into `buf`; never blocks, returns 0 when idle.
    pub fn read(&mut self, buf: &mut [u8]) -> usize {
        self.service_rx();
        let Some(transfer) = self.rx.as_mut() else {
            return 0;
        };
        // `DmaRxStreamBufView::pop` (esp-hal 1.0) loops until the whole
        // destination is filled; bound it by what the DMA has completed so
        // a read never blocks (found on the Thread BR H2, 2026-11-18).
        let available = transfer.available_bytes().min(buf.len());
        if available == 0 {
            return 0;
        }
        let count = transfer.pop(&mut buf[..available]);
        self.counters.rx_bytes = self.counters.rx_bytes.saturating_add(count as u32);
        count
    }

    /// The transmit buffer is free.
    pub fn write_ready(&mut self) -> bool {
        self.service_tx();
        matches!(self.tx, Tx::Idle(..))
    }

    /// Start transmitting up to [`UART_TX_BUFFER`] bytes of `data`; returns
    /// how many were taken (0 while the previous transfer runs).
    pub fn write(&mut self, data: &[u8]) -> usize {
        self.service_tx();
        if data.is_empty() {
            return 0;
        }
        // Only an idle buffer may be taken: replacing a running transfer
        // would drop it (and lose the transmitter for good).
        if !matches!(self.tx, Tx::Idle(..)) {
            return 0;
        }
        let Tx::Idle(tx, mut buf) = core::mem::replace(&mut self.tx, Tx::Lost) else {
            unreachable!("checked above")
        };
        let count = data.len().min(UART_TX_BUFFER);
        buf.as_mut_slice()[..count].copy_from_slice(&data[..count]);
        buf.set_length(count);
        match tx.write(buf) {
            Ok(transfer) => {
                self.tx = Tx::Busy(transfer);
                self.counters.tx_bytes = self.counters.tx_bytes.saturating_add(count as u32);
                self.counters.tx_transfers = self.counters.tx_transfers.saturating_add(1);
                count
            }
            Err((_, tx, buf)) => {
                self.tx = Tx::Idle(tx, buf);
                self.counters.tx_refused = self.counters.tx_refused.saturating_add(1);
                0
            }
        }
    }

    /// Line faults (framing/parity/glitch errors and overflows) since the
    /// last call, for the protocol's corrupted-frame accounting:
    /// `(faults, of which overruns)` (FIFO overflows and DMA restarts, i.e.
    /// bytes lost rather than corrupted).
    pub fn take_line_faults(&mut self) -> (u32, u32) {
        self.service_rx();
        (
            core::mem::take(&mut self.pending_line_faults),
            core::mem::take(&mut self.pending_overruns),
        )
    }

    pub fn counters(&self) -> UartCounters {
        self.counters
    }

    /// Change baud rate and flow control. Only while no transmit transfer
    /// is running (`Busy` otherwise); bytes in flight at the old rate are
    /// the caller's concern (ZRHP switches after `apply_delay_ms`).
    pub fn set_line(&mut self, line: LineConfig) -> Result<(), UartStreamError> {
        self.service_tx();
        let Tx::Idle(tx, _) = &mut self.tx else {
            return Err(UartStreamError::Busy);
        };
        tx.apply_uart_config(&uart_config(line))
            .map_err(|_| UartStreamError::Config)?;
        set_idle_rts(self.port, line.flow_control);
        self.line = line;
        Ok(())
    }

    fn service_tx(&mut self) {
        // The GDMA "total EOF" only says the DMA has read the buffer; UHCI
        // and the UART FIFO still hold the tail. Stopping the channel then
        // truncates the frame and can wedge UHCI (seen on the Thread BR H2,
        // 2026-11-18), so the transfer ends only once the UART transmitter
        // is idle as well (empty FIFO, transmit FSM idle) — the checks of
        // esp-hal's blocking `wait()`/`flush()`, without waiting.
        if let Tx::Busy(transfer) = &self.tx
            && transfer.is_done()
            && uart_tx_idle(self.port)
        {
            let Tx::Busy(transfer) = core::mem::replace(&mut self.tx, Tx::Lost) else {
                unreachable!()
            };
            let (tx, buf) = transfer.cancel();
            self.tx = Tx::Idle(tx, buf);
            self.counters.tx_completed = self.counters.tx_completed.saturating_add(1);
        }
    }

    fn service_rx(&mut self) {
        if self.rx.is_none() {
            return;
        }
        let faults = take_line_faults(self.port);
        if faults.line_error {
            self.counters.rx_line_errors = self.counters.rx_line_errors.saturating_add(1);
            self.pending_line_faults = self.pending_line_faults.saturating_add(1);
        }
        let restart = faults.overflow;
        if restart {
            self.counters.rx_overflow = self.counters.rx_overflow.saturating_add(1);
            self.pending_line_faults = self.pending_line_faults.saturating_add(1);
            self.pending_overruns = self.pending_overruns.saturating_add(1);
        }
        // Only a stopped DMA (every descriptor full, or a descriptor error)
        // needs a restart; the bytes it could not take are lost.
        let stopped = rx_stopped(self.dma_channel);
        if restart || stopped {
            if !restart {
                self.counters.rx_overflow = self.counters.rx_overflow.saturating_add(1);
                self.pending_line_faults = self.pending_line_faults.saturating_add(1);
                self.pending_overruns = self.pending_overruns.saturating_add(1);
            }
            let transfer = self.rx.take().expect("checked above");
            let (rx, buf) = transfer.cancel();
            self.rx = rx.read(buf).ok();
            listen_rx_eof(self.dma_channel);
        }
    }
}

/// Enable the receive channel's "successful EOF" interrupt and bind its
/// handler ([`crate::set_rx_notify`]). The stream drives the channel in
/// blocking mode, so esp-hal binds no handler of its own to it. Called
/// again after every (re)start, which may clear the channel's state.
fn listen_rx_eof(channel: usize) {
    use esp_hal::interrupt;
    use esp_hal::peripherals::Interrupt;
    let (irq, handler) = match channel {
        0 => (Interrupt::DMA_IN_CH0, dma_in_ch0),
        1 => (Interrupt::DMA_IN_CH1, dma_in_ch1),
        _ => (Interrupt::DMA_IN_CH2, dma_in_ch2),
    };
    let int = esp_hal::peripherals::DMA::regs().in_int_ch(channel);
    int.clr().write(|w| w.in_suc_eof().clear_bit_by_one());
    int.ena().modify(|_, w| w.in_suc_eof().set_bit());
    // SAFETY: the interrupt belongs to this stream's receive channel, which
    // nothing else drives; the handler only clears a flag and notifies.
    unsafe { interrupt::bind_interrupt(irq, handler.handler()) };
    let _ = interrupt::enable(irq, handler.priority());
}

fn rx_eof(channel: usize) {
    esp_hal::peripherals::DMA::regs()
        .in_int_ch(channel)
        .clr()
        .write(|w| w.in_suc_eof().clear_bit_by_one());
    crate::notify_rx();
}

#[esp_hal::handler(priority = esp_hal::interrupt::Priority::Priority1)]
fn dma_in_ch0() {
    rx_eof(0);
}

#[esp_hal::handler(priority = esp_hal::interrupt::Priority::Priority1)]
fn dma_in_ch1() {
    rx_eof(1);
}

#[esp_hal::handler(priority = esp_hal::interrupt::Priority::Priority1)]
fn dma_in_ch2() {
    rx_eof(2);
}

/// The UART has shifted out every byte: empty TX FIFO and an idle
/// transmit state machine (esp-hal `UartTx::flush`).
fn uart_tx_idle(port: UartPort) -> bool {
    macro_rules! idle {
        ($uart:ident) => {{
            let regs = esp_hal::peripherals::$uart::regs();
            regs.status().read().txfifo_cnt().bits() == 0
                && regs.fsm_status().read().st_utx_out().bits() == 0
        }};
    }
    match port {
        UartPort::Uart0 => idle!(UART0),
        UartPort::Uart1 => idle!(UART1),
    }
}

/// Whether the GDMA receive channel stopped (`in_dscr_empty`,
/// `in_dscr_err`). Read only: the DMA can stop at any instant, and clearing
/// the flags here would lose a stop that came after the read — the stream
/// would stay deaf. The restart clears them with the channel at rest
/// (esp-hal `do_prepare`); the successful-EOF flag belongs to its interrupt
/// ([`rx_eof`]).
fn rx_stopped(channel: usize) -> bool {
    let regs = esp_hal::peripherals::DMA::regs();
    let raw = regs.in_int_ch(channel).raw().read();
    raw.in_dscr_empty().bit_is_set() || raw.in_dscr_err().bit_is_set()
}

struct LineFaults {
    line_error: bool,
    overflow: bool,
}

/// Read and clear the UART's raw error flags (framing, parity, glitch, RX
/// FIFO overflow) directly: the receive half is inside the DMA transfer.
/// Only the flags read as set are cleared: one that rises in between is
/// seen by the next call.
fn take_line_faults(port: UartPort) -> LineFaults {
    macro_rules! poll {
        ($uart:ident) => {{
            let regs = esp_hal::peripherals::$uart::regs();
            let raw = regs.int_raw().read();
            let faults = LineFaults {
                line_error: raw.frm_err().bit_is_set()
                    || raw.parity_err().bit_is_set()
                    || raw.glitch_det().bit_is_set(),
                overflow: raw.rxfifo_ovf().bit_is_set(),
            };
            if faults.line_error || faults.overflow {
                regs.int_clr().write(|w| {
                    w.frm_err().bit(raw.frm_err().bit());
                    w.parity_err().bit(raw.parity_err().bit());
                    w.glitch_det().bit(raw.glitch_det().bit());
                    w.rxfifo_ovf().bit(raw.rxfifo_ovf().bit())
                });
            }
            faults
        }};
    }
    match port {
        UartPort::Uart0 => poll!(UART0),
        UartPort::Uart1 => poll!(UART1),
    }
}

/// With flow control off the UART drives RTS from `CONF0.SW_RTS`, whose
/// reset value (0) holds RTS high: a peer with flow control on would never
/// send. Assert it ("ready", RTS low) then, so a mixed pair degrades to no
/// flow control instead of stalling (spec 11.5, N10; measured on the Thread
/// BR board). With flow control on the hardware drives RTS and the bit is
/// left at its reset value.
fn set_idle_rts(port: UartPort, flow_control: bool) {
    macro_rules! apply {
        ($uart:ident) => {{
            let regs = esp_hal::peripherals::$uart::regs();
            regs.conf0().modify(|_, w| w.sw_rts().bit(!flow_control));
            // CONF0 lives in the UART core clock domain (esp-hal `sync_regs`).
            regs.reg_update().modify(|_, w| w.reg_update().set_bit());
            while regs.reg_update().read().reg_update().bit_is_set() {}
        }};
    }
    match port {
        UartPort::Uart0 => apply!(UART0),
        UartPort::Uart1 => apply!(UART1),
    }
}

fn uart_config(line: LineConfig) -> uart::Config {
    let hw_flow_ctrl = if line.flow_control {
        HwFlowControl {
            cts: CtsConfig::Enabled,
            rts: RtsConfig::Enabled(RTS_THRESHOLD),
        }
    } else {
        HwFlowControl::default()
    };
    uart::Config::default()
        .with_baudrate(line.baud)
        .with_hw_flow_ctrl(hw_flow_ctrl)
}

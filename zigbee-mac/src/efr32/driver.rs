//! Pure-Rust IEEE 802.15.4 radio driver for Silicon Labs EFR32MG1P.
//!
//! The EFR32MG1P is an ARM Cortex-M4F multi-protocol SoC with an integrated
//! 2.4 GHz radio supporting IEEE 802.15.4, BLE, and proprietary protocols.
//! This driver configures the radio entirely through memory-mapped registers —
//! **no RAIL library, no GSDK binary blobs required**.
//!
//! # Radio hardware blocks
//! - **RAC** (Radio Controller): top-level radio state machine, PA control
//! - **FRC** (Frame Controller): frame formatting, preamble, sync word, CRC
//! - **MODEM**: modulation/demodulation (O-QPSK 250kbps for 802.15.4)
//! - **SYNTH**: frequency synthesizer (PLL) for channel selection
//! - **AGC**: automatic gain control, RSSI measurement
//! - **BUFC**: buffer controller for TX/RX FIFOs
//! - **CRC**: hardware CRC engine (part of FRC block)
//!
//! # Architecture
//! ```text
//! Efr32Driver (pure Rust, async)
//!   ├── CMU registers (0x400E4000)
//!   │     └── enable_clocks()    → enable RAC, FRC, MODEM, SYNTH, AGC, BUFC
//!   ├── RAC registers (0x40084000)
//!   │     ├── radio_init()       → configure for 802.15.4 mode
//!   │     ├── set_tx_power()     → PA power control
//!   │     └── radio_sleep/wake() → power management
//!   ├── FRC registers (0x40080000)
//!   │     └── configure frame format, CRC-16
//!   ├── MODEM registers (0x40086000)
//!   │     └── O-QPSK 250kbps configuration
//!   ├── SYNTH registers (0x40083000)
//!   │     └── set_channel()      → program PLL for channel frequency
//!   ├── AGC registers (0x40087000)
//!   │     └── energy_detect()    → RSSI measurement
//!   ├── BUFC registers (0x40081000)
//!   │     ├── transmit()         → load TX buffer, trigger TX
//!   │     └── receive()          → configure RX buffer
//!   └── IRQ → Embassy Signal for async TX/RX completion
//! ```
//!
//! # Register Values
//! Radio configuration registers were extracted from a working RAIL-based
//! Zigbee firmware running on an IKEA TRÅDFRI EFR32MG1P module. The MODEM,
//! RAC, FRC, and AGC register blocks are programmed with these exact values
//! to configure the radio for IEEE 802.15.4 O-QPSK 250 kbps operation.

use core::sync::atomic::{AtomicBool, AtomicI8, AtomicU8, AtomicU32, Ordering};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;

#[cfg(feature = "efr32-trace")]
macro_rules! efr32_trace {
    ($($arg:tt)*) => {
        rtt_target::rprintln!($($arg)*);
    };
}

#[cfg(not(feature = "efr32-trace"))]
macro_rules! efr32_trace {
    ($($arg:tt)*) => {};
}

// ── EFR32MG1 Peripheral Base Addresses ──────────────────────────

/// Clock Management Unit — controls peripheral clock gating.
const CMU_BASE: u32 = 0x400E_4000;

/// Radio Controller — top-level radio state machine.
const RAC_BASE: u32 = 0x4008_4000;

/// Frame Controller — frame formatting, preamble, sync word, CRC.
const FRC_BASE: u32 = 0x4008_0000;

/// Modem — modulation/demodulation engine.
const MODEM_BASE: u32 = 0x4008_6000;

/// Frequency Synthesizer — PLL for channel selection.
const SYNTH_BASE: u32 = 0x4008_3000;

/// Automatic Gain Control — receiver gain and RSSI.
const AGC_BASE: u32 = 0x4008_7000;

/// Buffer Controller — TX/RX DMA-like FIFO management.
/// CMSIS TypeDef struct at 0x40081000 (NOT 0x40082000).
const BUFC_BASE: u32 = 0x4008_1000;

/// Radio CRC engine used by FRC.
const CRC_BASE: u32 = 0x4008_2000;
const CRC_CTRL: u32 = CRC_BASE;
const CRC_CMD: u32 = CRC_BASE + 0x008;
const CRC_INIT: u32 = CRC_BASE + 0x010;
const CRC_POLY: u32 = CRC_BASE + 0x018;

/// GPIO controller base.
const _GPIO_BASE: u32 = 0x4000_A000;

// ── CMU Register Offsets (from CMSIS efr32fg1v_cmu.h TypeDef) ──
//
// CRITICAL: these offsets differ significantly from other ARM chips.
// The EFR32 Series 1 CMU layout has many reserved gaps.

/// CMU control register (0x000).
const _CMU_CTRL: u32 = CMU_BASE; // offset 0x000
/// CMU oscillator enable command register (0x060, NOT 0x020).
const CMU_OSCENCMD: u32 = CMU_BASE + 0x060;
/// CMU HFCLK select command register (0x074, NOT 0x068).
const CMU_HFCLKSEL: u32 = CMU_BASE + 0x074;
/// CMU status register (0x090, NOT 0x01C).
/// Bit 0 = HFRCOENS, Bit 2 = HFXOENS, Bit 3 = HFXORDY.
const CMU_STATUS: u32 = CMU_BASE + 0x090;
/// HFCLK status register (0x094). Bits[2:0] = selected source.
const _CMU_HFCLKSTATUS: u32 = CMU_BASE + 0x094;
/// High-frequency bus clock enable register 0 (0x0B0).
/// Bit 1 = GPIO.
const CMU_HFBUSCLKEN0: u32 = CMU_BASE + 0x0B0;
/// High-frequency peripheral clock enable register 0 (0x0C0).
const CMU_HFPERCLKEN0: u32 = CMU_BASE + 0x0C0;
/// Radio clock enable register 0 (0x0C8).
/// Individual radio peripheral enables: FRC, AGC, MODEM, etc.
const CMU_RADIOCLKEN0: u32 = CMU_BASE + 0x0C8;

// ── RAC Register Offsets (from CMSIS efr32fg1v_rac.h TypeDef) ──
//
// CRITICAL: verified against official CMSIS header.
// RAC has a complex layout with sequencer regs, RF front-end, etc.

const _RAC_RXENSRCEN: u32 = RAC_BASE; // offset 0x000
const RAC_STATUS: u32 = RAC_BASE + 0x004;
const RAC_CMD: u32 = RAC_BASE + 0x008;
const RAC_CTRL: u32 = RAC_BASE + 0x00C;
const _RAC_FORCESTATE: u32 = RAC_BASE + 0x010;
const RAC_IF: u32 = RAC_BASE + 0x014;
const _RAC_IFS: u32 = RAC_BASE + 0x018;
const RAC_IFC: u32 = RAC_BASE + 0x01C; // was 0x018!
const _RAC_IEN: u32 = RAC_BASE + 0x020; // was 0x01C!
// Sequencer registers
const RAC_SEQSTATUS: u32 = RAC_BASE + 0x03C;
const RAC_SEQCMD: u32 = RAC_BASE + 0x040;
const _RAC_R0: u32 = RAC_BASE + 0x048;
const _RAC_R6: u32 = RAC_BASE + 0x060;
const RAC_VECTADDR: u32 = RAC_BASE + 0x07C; // was 0x058 (=R4)!
const RAC_SEQCTRL: u32 = RAC_BASE + 0x080; // was 0x014!
const RAC_SR0: u32 = RAC_BASE + 0x088;
// xG1 atomic register aliases used by RAIL immediately before TXEN.
const RAC_SR0_SET: u32 = 0x4608_4088;
const RAC_SR0_CLEAR: u32 = 0x4408_4088;
const _RAC_SR1: u32 = RAC_BASE + 0x08C;
const _RAC_SR2: u32 = RAC_BASE + 0x090;
const _RAC_SR3: u32 = RAC_BASE + 0x094;
const RAC_SYNTHREGCTRL: u32 = RAC_BASE + 0x09C;
const RAC_VCOCTRL: u32 = RAC_BASE + 0x0A0;
// RF front-end registers
const _RAC_LNAMIXCTRL: u32 = RAC_BASE + 0x0FC;
const _RAC_LNAMIXCTRL1: u32 = RAC_BASE + 0x134;
const RAC_IFPGACTRL: u32 = RAC_BASE + 0x138;
const RAC_IFFILTCTRL: u32 = RAC_BASE + 0x140;
const RAC_IFADCCTRL: u32 = RAC_BASE + 0x144;

// Sequencer commands (RAC_SEQCMD at 0x040)
const RAC_SEQCMD_HALT: u32 = 1 << 0;
const _RAC_SEQCMD_STEP: u32 = 1 << 1;
const RAC_SEQCMD_RESUME: u32 = 1 << 2;

// ── RAC Commands ────────────────────────────────────────────────

const RAC_CMD_TXEN: u32 = 1 << 0;
const _RAC_CMD_FORCETX: u32 = 1 << 1;
const _RAC_CMD_TXONCCA: u32 = 1 << 2;
const RAC_CMD_CLEARTXEN: u32 = 1 << 3;
const _RAC_CMD_TXAFTERFRAME: u32 = 1 << 4;
const RAC_CMD_TXDIS: u32 = 1 << 5; // was 1<<2!
const RAC_CMD_CLEARRXOVERFLOW: u32 = 1 << 6;
const _RAC_CMD_RXCAL: u32 = 1 << 7;
const RAC_CMD_RXDIS: u32 = 1 << 8; // was 1<<3!
// Note: NO RXEN in RAC_CMD — RX is started via RAC_RXENSRCEN register
const RAC_CTRL_FORCEDISABLE: u32 = 1 << 0;

// ── RAC Status Bits ─────────────────────────────────────────────

const RAC_STATUS_STATE_SHIFT: u32 = 24;
const RAC_STATUS_STATE_MASK: u32 = 0x0F << RAC_STATUS_STATE_SHIFT;
const _RAC_STATUS_DEMODENS: u32 = 1 << 29;
const _RAC_STATUS_TXENS: u32 = 1 << 30;
const _RAC_STATUS_RXENS: u32 = 1 << 31;
// Authoritative xG1 state encodings from efr32fg1v_rac.h. In particular,
// state 6 is RXOVERFLOW, not TX; TX is state 9.
const RAC_STATE_OFF: u32 = 0x00;
const RAC_STATE_RXWARM: u32 = 0x01;
const RAC_STATE_RXSEARCH: u32 = 0x02;
const RAC_STATE_RXFRAME: u32 = 0x03;
const RAC_STATE_RXPD: u32 = 0x04;
const RAC_STATE_RX2RX: u32 = 0x05;
const RAC_STATE_RXOVERFLOW: u32 = 0x06;
const RAC_STATE_RX2TX: u32 = 0x07;
const RAC_STATE_TXWARM: u32 = 0x08;
const RAC_STATE_TX: u32 = 0x09;
const RAC_STATE_TXPD: u32 = 0x0A;
const RAC_STATE_TX2RX: u32 = 0x0B;
const RAC_STATE_TX2TX: u32 = 0x0C;
const RAC_STATE_SHUTDOWN: u32 = 0x0D;
const RAC_STATE_POR: u32 = 0x0E;

// ── Sequencer RAM Variables (from VDowbensky/efr32_baremetal) ───
//
// The RAC sequencer uses RAM at 0x21000000 for microcode and
// variables at 0x21000EFC-0x21000FFF for configuration.
// The xg1 register map overlays a small SEQ register block at the top of
// that window (0x21000FEC-0x21000FFC), so only a subset of this region is
// plain scratch RAM.

/// Sequencer control register (NOT in RAC peripheral — it's in RAM!)
const SEQ_CONTROL_REG: u32 = 0x2100_0EFC;
/// Radio state transitions (SEQ->REG000)
const SEQ_TRANSITIONS: u32 = 0x2100_0F00;
/// RX warm-up time (SEQ->REG09C)
const SEQ_RX_WARMTIME: u32 = 0x2100_0F9C;
/// RX search time (SEQ->REG0A0)
const SEQ_RX_SEARCHTIME: u32 = 0x2100_0FA0;
/// RX→TX turnaround (SEQ->REG0A4)
const SEQ_RX_TX_TIME: u32 = 0x2100_0FA4;
/// RX frame→TX time (SEQ->REG0A8)
const SEQ_RXFRAME_TX_TIME: u32 = 0x2100_0FA8;
/// TX warm-up time (SEQ->REG0AC)
const SEQ_TX_WARMTIME: u32 = 0x2100_0FAC;
/// TX→RX turnaround (SEQ->REG0B0)
const SEQ_TX_RX_TIME: u32 = 0x2100_0FB0;
/// TX→RX search time (SEQ->REG0B4)
const SEQ_TX_RX_SEARCHTIME: u32 = 0x2100_0FB4;
/// TX→TX time (SEQ->REG0B8)
const SEQ_TX_TX_TIME: u32 = 0x2100_0FB8;
const RX_WARM_TICKS: u32 = 461;
const TX_WARM_TICKS: u32 = 432;
const TX_PRE_TICKS: u32 = 336;
/// xg1 sequencer PA slice control.
const SEQ_PA_SLICES: u32 = 0x2100_0FC0;
/// xg1 sequencer RX PA CTUNE.
const SEQ_RX_PA_CTUNE: u32 = 0x2100_0FC4;
/// xg1 sequencer TX PA CTUNE.
const SEQ_TX_PA_CTUNE: u32 = 0x2100_0FC8;
/// xg1 SEQ dynamic-channel-power table pointer.
const SEQ_DYNAMIC_CHPWR_TABLE: u32 = 0x2100_0FEC;
/// xg1 SEQ PHYINFO pointer.
const SEQ_PHYINFO: u32 = 0x2100_0FF0;
/// xg1 SEQ miscellaneous control.
const SEQ_MISC: u32 = 0x2100_0FF4;
/// SYNTH LPF control RX (xg1 SEQ register at 0xFF8)
const SEQ_SYNTHLPFCTRLRX: u32 = 0x2100_0FF8;
/// SYNTH LPF control TX (xg1 SEQ register at 0xFFC)
const SEQ_SYNTHLPFCTRLTX: u32 = 0x2100_0FFC;

// ── RAC IRQ Bits (from GSDK RAC_field.py) ────────────────────
// NOTE: RAC_IF does NOT have TXDONE/RXDONE — those are FRC_IF only.
const _RAC_IF_STATECHANGE: u32 = 1 << 0;
const _RAC_IF_STIMCMPEV: u32 = 1 << 1;
const _RAC_IF_BUSERROR: u32 = 1 << 2;

// ── FRC Register Offsets (from CMSIS TypeDef at 0x40080000) ─────

/// FRC status register (read-only).
const _FRC_STATUS: u32 = FRC_BASE; // offset 0x000
/// FRC data filter control.
const FRC_DFLCTRL: u32 = FRC_BASE + 0x004;
/// FRC max frame length.
const _FRC_MAXLENGTH: u32 = FRC_BASE + 0x008;
/// FRC address filter control.
const _FRC_ADDRFILTCTRL: u32 = FRC_BASE + 0x00C;
/// FRC data buffer register.
const _FRC_DATABUFFER: u32 = FRC_BASE + 0x010;
/// FRC word counter.
const _FRC_WCNT: u32 = FRC_BASE + 0x014;
/// FRC word count compare 0 — set to (payload_bytes - 1) before TX.
const FRC_WCNTCMP0: u32 = FRC_BASE + 0x018;
/// FRC word count compare 1.
const _FRC_WCNTCMP1: u32 = FRC_BASE + 0x01C;
/// FRC word count compare 2.
const _FRC_WCNTCMP2: u32 = FRC_BASE + 0x020;
/// FRC command register — BIT(0)=RXABORT, BIT(1)=FRAMEDETRESUME.
const FRC_CMD: u32 = FRC_BASE + 0x024;
/// FRC whitening control.
const _FRC_WHITECTRL: u32 = FRC_BASE + 0x028;
/// FRC whitening polynomial.
const _FRC_WHITEPOLY: u32 = FRC_BASE + 0x02C;
/// FRC whitening init value.
const _FRC_WHITEINIT: u32 = FRC_BASE + 0x030;
/// FRC FEC control register.
const FRC_FECCTRL: u32 = FRC_BASE + 0x034;
/// FRC block RAM address.
const FRC_BLOCKRAMADDR: u32 = FRC_BASE + 0x038;
/// FRC convolutional RAM address.
const FRC_CONVRAMADDR: u32 = FRC_BASE + 0x03C;
/// FRC control register — bits[10:8]=BITSPERWORD, bit[5]=BITORDER.
const FRC_CTRL: u32 = FRC_BASE + 0x040;
/// FRC RX control register.
const FRC_RXCTRL: u32 = FRC_BASE + 0x044;
/// FRC trail TX data control.
const _FRC_TRAILTXDATACTRL: u32 = FRC_BASE + 0x048;
/// FRC trailing RX data register.
const FRC_TRAILRXDATA: u32 = FRC_BASE + 0x04C;
/// FRC sequence counter.
const _FRC_SCNT: u32 = FRC_BASE + 0x050;
/// FRC interrupt flag register.
const FRC_IF: u32 = FRC_BASE + 0x060;
/// FRC interrupt flag set register.
const _FRC_IFS: u32 = FRC_BASE + 0x064;
/// FRC interrupt flag clear register.
const FRC_IFC: u32 = FRC_BASE + 0x068;
/// FRC interrupt enable register.
const FRC_IEN: u32 = FRC_BASE + 0x06C;
/// FRC buffer mode register. xG1 offset is 0x070.
const FRC_BUFFERMODE: u32 = FRC_BASE + 0x070;
/// FRC sniffer control register. xG1 offset is 0x07C.
const FRC_SNIFFCTRL: u32 = FRC_BASE + 0x07C;
/// Frame Control Descriptor 0 (TX descriptor).
const FRC_FCD0: u32 = FRC_BASE + 0x0A0;
/// Frame Control Descriptor 1.
const FRC_FCD1: u32 = FRC_BASE + 0x0A4;
/// Frame Control Descriptor 2 (RX descriptor).
const FRC_FCD2: u32 = FRC_BASE + 0x0A8;
/// Frame Control Descriptor 3.
const FRC_FCD3: u32 = FRC_BASE + 0x0AC;

// ── FRC Command Bits (FRC_CMD at 0x024) ─────────────────────────

/// Abort current RX operation.
const FRC_CMD_RXABORT: u32 = 1 << 0;
/// Resume frame detection after abort.
const FRC_CMD_FRAMEDETRESUME: u32 = 1 << 1;

// ── FRC Interrupt Flag Bits (FRC_IF at 0x060) ───────────────────

const FRC_IF_TXDONE: u32 = 1 << 0;
const FRC_IF_TXAFTERFRAMEDONE: u32 = 1 << 1;
const _FRC_IF_TXABORTED: u32 = 1 << 2;
const _FRC_IF_TXUF: u32 = 1 << 3;
const FRC_IF_RXDONE: u32 = 1 << 4;
const _FRC_IF_RXABORTED: u32 = 1 << 5;
const FRC_IF_FRAMEERROR: u32 = 1 << 6;
const _FRC_IF_BLOCKERROR: u32 = 1 << 7;
const FRC_IF_RXOF: u32 = 1 << 8;
const FRC_IF_WCNTCMP2: u32 = 1 << 11;

// ── MODEM Register Offsets (CMSIS: efr32fg1v_modem.h) ──────────
// 0x000–0x010 are read-only status registers; first writable is MIXCTRL at 0x014.

/// MODEM status register (RO).
const _MODEM_STATUS: u32 = MODEM_BASE; // offset 0x000

// ── SYNTH Register Offsets (CMSIS: efr32fg1v_synth.h) ──────────

/// SYNTH status register (RO).
const _SYNTH_STATUS: u32 = SYNTH_BASE; // offset 0x000
/// SYNTH command register (WO).
const _SYNTH_CMD: u32 = SYNTH_BASE + 0x004;
/// SYNTH control register.
const SYNTH_CTRL: u32 = SYNTH_BASE + 0x008;
/// SYNTH calibration control register.
const _SYNTH_CALCTRL: u32 = SYNTH_BASE + 0x00C;
/// SYNTH frequency register (base frequency).
const SYNTH_FREQ: u32 = SYNTH_BASE + 0x02C;
/// SYNTH IF frequency register.
const SYNTH_IFFREQ: u32 = SYNTH_BASE + 0x030;
/// SYNTH divider control (LO divider).
const SYNTH_DIVCTRL: u32 = SYNTH_BASE + 0x034;
/// SYNTH channel control register (channel number).
const SYNTH_CHCTRL: u32 = SYNTH_BASE + 0x038;
/// SYNTH channel spacing register.
const SYNTH_CHSP: u32 = SYNTH_BASE + 0x03C;
/// SYNTH calibration offset register.
const _SYNTH_CALOFFSET: u32 = SYNTH_BASE + 0x040;
/// SYNTH VCO tuning register.
const _SYNTH_VCOTUNING: u32 = SYNTH_BASE + 0x044;

// ── AGC Register Offsets (CMSIS: efr32fg1v_agc.h) ──────────────
// 0x000–0x00C are read-only status registers; first writable is CTRL0 at 0x014.

/// AGC control register 0.
const _AGC_CTRL0: u32 = AGC_BASE + 0x014;
/// AGC status register 0.
const AGC_STATUS0: u32 = AGC_BASE;
/// AGC RSSI register — current received signal strength (RO, 0x008).
const AGC_RSSI: u32 = AGC_BASE + 0x008;
/// AGC.STATUS0.CCA: asserted when the configured CCA threshold is clear.
const AGC_STATUS0_CCA: u32 = 1 << 10;

// ── BUFC Register Offsets (from CMSIS TypeDef at 0x40081000) ────

// Buffer 0 — used for TX
const BUFC_BUF0_CTRL: u32 = BUFC_BASE; // offset 0x000
const BUFC_BUF0_ADDR: u32 = BUFC_BASE + 0x004;
const _BUFC_BUF0_WRITEOFFSET: u32 = BUFC_BASE + 0x008;
const _BUFC_BUF0_READOFFSET: u32 = BUFC_BASE + 0x00C;
const _BUFC_BUF0_READDATA: u32 = BUFC_BASE + 0x014;
const BUFC_BUF0_WRITEDATA: u32 = BUFC_BASE + 0x018;
const _BUFC_BUF0_STATUS: u32 = BUFC_BASE + 0x020;
const BUFC_BUF0_THRESHOLDCTRL: u32 = BUFC_BASE + 0x024;
const BUFC_BUF0_CMD: u32 = BUFC_BASE + 0x028;

// Buffer 1 — used for RX
const BUFC_BUF1_CTRL: u32 = BUFC_BASE + 0x030;
const BUFC_BUF1_ADDR: u32 = BUFC_BASE + 0x034;
const _BUFC_BUF1_WRITEOFFSET: u32 = BUFC_BASE + 0x038;
const _BUFC_BUF1_READOFFSET: u32 = BUFC_BASE + 0x03C;
const BUFC_BUF1_READDATA: u32 = BUFC_BASE + 0x044;
const BUFC_BUF1_STATUS: u32 = BUFC_BASE + 0x050;
const BUFC_BUF1_THRESHOLDCTRL: u32 = BUFC_BASE + 0x054;
const BUFC_BUF1_CMD: u32 = BUFC_BASE + 0x058;

// Buffer 2 — used by the hardware RX packet queue / metadata path.
const BUFC_BUF2_CTRL: u32 = BUFC_BASE + 0x060;
const BUFC_BUF2_ADDR: u32 = BUFC_BASE + 0x064;
const _BUFC_BUF2_STATUS: u32 = BUFC_BASE + 0x080;
const BUFC_BUF2_THRESHOLDCTRL: u32 = BUFC_BASE + 0x084;
const BUFC_BUF2_CMD: u32 = BUFC_BASE + 0x088;

// BUFC interrupt registers
const BUFC_IF: u32 = BUFC_BASE + 0x0E0;
const BUFC_IFC: u32 = BUFC_BASE + 0x0E8;

/// BUFC control values captured from the working GSDK stack.
///
/// Series-1 RAIL uses three hardware buffers:
/// - BUF0: TX FIFO
/// - BUF1: RX FIFO
/// - BUF2: RX packet queue / metadata
///
/// Our earlier pure-Rust bring-up only configured BUF0/BUF1 and left BUF2
/// disabled, which matches the observed "TX works, RX never lands in BUFC"
/// failure mode. These control values are taken from a runtime capture of the
/// working EFR32MG1 GSDK firmware during active scan. Series-1 RAIL encodes
/// the FIFO capacity as `1 << (CTRL + 6)`, giving 128 bytes for BUF0,
/// 512 bytes for BUF1, and 64 bytes for BUF2.
const BUFC_BUF0_CTRL_GSDK: u32 = 0x0000_0001;
const BUFC_BUF1_CTRL_GSDK: u32 = 0x0000_0003;
const BUFC_BUF2_CTRL_GSDK: u32 = 0x0000_0000;
const BUFC_BUF0_THRESHOLD_GSDK: u32 = 0x0000_0FFF;
const BUFC_BUF1_THRESHOLD_GSDK: u32 = 0x0000_0FFF;
const BUFC_BUF2_THRESHOLD_GSDK: u32 = 0x0000_0003;

// ── NVIC registers / IRQ numbers ───────────────────────────────

const NVIC_ISER0: u32 = 0xE000_E100;
const NVIC_ICPR0: u32 = 0xE000_E280;
const NVIC_IPR_BASE: u32 = 0xE000_E400;

// IRQ numbers match examples/efr32mg1-sensor/src/vectors.rs.
const IRQ_FRC_PRI: u32 = 1;
const IRQ_FRC: u32 = 3;
const _IRQ_MODEM: u32 = 4;
const IRQ_RAC_SEQ: u32 = 5;
const IRQ_RAC_RSM: u32 = 6;
const IRQ_BUFC: u32 = 7;
const _IRQ_AGC: u32 = 27;
const _IRQ_PROTIMER: u32 = 28;
const _IRQ_SYNTH: u32 = 30;
const PROTIMER_BASE: u32 = 0x4008_5000;
const PROTIMER_CTRL: u32 = PROTIMER_BASE; // offset 0x000
const PROTIMER_CMD: u32 = PROTIMER_BASE + 0x004;
const _PROTIMER_STATUS: u32 = PROTIMER_BASE + 0x00C;
const _PROTIMER_PRECNT: u32 = PROTIMER_BASE + 0x010;
const _PROTIMER_BASECNT: u32 = PROTIMER_BASE + 0x014;
const PROTIMER_WRAPCNT: u32 = PROTIMER_BASE + 0x018;
const PROTIMER_PRECNTTOP: u32 = PROTIMER_BASE + 0x028;
const PROTIMER_WRAPCNTTOP: u32 = PROTIMER_BASE + 0x030;
const PROTIMER_IFC: u32 = PROTIMER_BASE + 0x064;
const PROTIMER_IEN: u32 = PROTIMER_BASE + 0x068;

// ── Static RAM buffers for BUFC DMA ─────────────────────────────

/// BUFC FIFO storage must remain word-aligned while the radio is active.
#[repr(C, align(4))]
struct AlignedBuf<const N: usize>([u8; N]);

/// TX RAM buffer pointed to by BUFC BUF0_ADDR.
static BUFC_TX_RAM: SyncUnsafeCell<AlignedBuf<128>> = SyncUnsafeCell::new(AlignedBuf([0u8; 128]));
/// RX RAM buffer pointed to by BUFC BUF1_ADDR.
static BUFC_RX_RAM: SyncUnsafeCell<AlignedBuf<512>> = SyncUnsafeCell::new(AlignedBuf([0u8; 512]));
/// RX packet-queue / metadata buffer pointed to by BUFC BUF2_ADDR.
static BUFC_RX_META_RAM: SyncUnsafeCell<AlignedBuf<64>> =
    SyncUnsafeCell::new(AlignedBuf([0u8; 64]));
/// Fixed MAC/PHY helper table captured from the working xg1 IEEE 802.15.4 GSDK image.
static SEQ_PHYINFO_MISC_TABLE: [u32; 3] = [0x0000_19E1, 0x0000_19E1, 0x0000_0000];
/// Fixed frame-coding table captured from the working xg1 IEEE 802.15.4 GSDK image.
static SEQ_PHYINFO_FRAME_CODING: [u8; 26] = [
    0x19, 0x3F, 0x01, 0x06, 0x04, 0x10, 0x01, 0x00, 0x00, 0x01, 0x01, 0x06, 0x00, 0x10, 0x27, 0x00,
    0x00, 0x09, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
];
/// Runtime-built xg1 PHYINFO structure for the sequencer.
static SEQ_PHYINFO_WORDS: SyncUnsafeCell<[u32; 19]> = SyncUnsafeCell::new([0u32; 19]);

// ── Register access helpers ─────────────────────────────────────

#[inline(always)]
fn reg_write(addr: u32, val: u32) {
    unsafe { core::ptr::write_volatile(addr as *mut u32, val) };
}

#[inline(always)]
fn reg_read(addr: u32) -> u32 {
    unsafe { core::ptr::read_volatile(addr as *const u32) }
}

#[inline(always)]
fn read_agc_rssi_dbm() -> i8 {
    // xG1 AGC.RSSI.RSSIINT is the signed byte at bits [15:8].
    ((reg_read(AGC_RSSI) >> 8) & 0xFF) as u8 as i8
}

fn rac_state_label(state: u32) -> &'static str {
    match state {
        RAC_STATE_OFF => "OFF",
        RAC_STATE_RXWARM => "RXWARM",
        RAC_STATE_RXSEARCH => "RXSEARCH",
        RAC_STATE_RXFRAME => "RXFRAME",
        RAC_STATE_RXPD => "RXPD",
        RAC_STATE_RX2RX => "RX2RX",
        RAC_STATE_RXOVERFLOW => "RXOVERFLOW",
        RAC_STATE_RX2TX => "RX2TX",
        RAC_STATE_TXWARM => "TXWARM",
        RAC_STATE_TX => "TX",
        RAC_STATE_TXPD => "TXPD",
        RAC_STATE_TX2RX => "TX2RX",
        RAC_STATE_TX2TX => "TX2TX",
        RAC_STATE_SHUTDOWN => "SHUTDOWN",
        RAC_STATE_POR => "POR",
        _ => "UNKNOWN",
    }
}

/// Read-modify-write: set bits in a register.
#[inline(always)]
fn _reg_set_bits(addr: u32, bits: u32) {
    let old = reg_read(addr);
    reg_write(addr, old | bits);
}

/// Read-modify-write: clear bits in a register.
#[inline(always)]
fn _reg_clear_bits(addr: u32, bits: u32) {
    let old = reg_read(addr);
    reg_write(addr, old & !bits);
}

#[inline(always)]
fn nvic_set_priority(irq: u32, priority: u8) {
    unsafe { core::ptr::write_volatile((NVIC_IPR_BASE + irq) as *mut u8, priority << 5) };
}

#[inline(always)]
fn nvic_clear_pending(irq: u32) {
    reg_write(NVIC_ICPR0, 1u32 << irq);
}

#[inline(always)]
fn nvic_enable(irq: u32) {
    reg_write(NVIC_ISER0, 1u32 << irq);
}

fn encode_pa_dbm(dbm: i8) -> u8 {
    const PA_DBM_TABLE: [u8; 41] = [
        1, 2, 3, 3, 3, 4, 4, 5, 6, 6, 7, 7, 8, 9, 11, 12, 13, 15, 17, 20, 22, 25, 28, 31, 35, 39,
        44, 50, 56, 63, 71, 81, 93, 110, 134, 144, 150, 150, 150, 150, 150,
    ];
    PA_DBM_TABLE[(dbm.clamp(-20, 20) + 20) as usize]
}

fn encode_pa_slices(level: u8) -> u32 {
    let level = level.clamp(1, 248) as u32;
    let bootstrap = u32::from(level > 201);
    let (cascode, slice, stripe) = if level <= 31 {
        (1, 1, level)
    } else if level < 63 {
        (3, 3, level - 31)
    } else if level < 94 {
        (7, 7, level - 62)
    } else if level < 125 {
        (15, 15, level - 93)
    } else if level < 156 {
        (31, 31, level - 124)
    } else if level < 187 {
        (63, 63, level - 155)
    } else if level < 218 {
        (if level < 202 { 127 } else { 255 }, 127, level - 186)
    } else {
        (255, 255, level - 217)
    };

    (bootstrap << 3) | (cascode << 6) | (slice << 14) | (stripe << 24)
}

fn encode_pa_ctune(value: u8) -> u32 {
    let value = value.min(31) as u32;
    (value & 0x7) | (value << 4)
}

// ── Async completion signals ────────────────────────────────────

/// TX completion signal (set from IRQ handler).
static TX_DONE: Signal<CriticalSectionRawMutex, bool> = Signal::new();

/// RX completion signal (set from IRQ handler).
static RX_DONE: Signal<CriticalSectionRawMutex, ()> = Signal::new();

// Static RX buffer — written by IRQ handler, read after signal.
struct SyncUnsafeCell<T>(core::cell::UnsafeCell<T>);
unsafe impl<T> Sync for SyncUnsafeCell<T> {}

impl<T> SyncUnsafeCell<T> {
    const fn new(value: T) -> Self {
        Self(core::cell::UnsafeCell::new(value))
    }
    fn get(&self) -> *mut T {
        self.0.get()
    }
}

/// Maximum IEEE 802.15.4 frame size (PHY payload = 127 bytes).
const MAX_FRAME_LEN: usize = 127;

static RX_BUF: SyncUnsafeCell<[u8; MAX_FRAME_LEN]> = SyncUnsafeCell::new([0u8; MAX_FRAME_LEN]);
/// State of [`RX_BUF`]. A frame is acknowledged only if the FRC IRQ can store
/// it, and a stored frame waits until the task has read it: its sender does
/// not repeat it.
static RX_SLOT: AtomicU8 = AtomicU8::new(RX_SLOT_CLOSED);
/// The FRC IRQ may store a frame.
const RX_SLOT_FREE: u8 = 0;
/// A frame waits for the task.
const RX_SLOT_FULL: u8 = 1;
/// The task is about to stop the receiver: a frame stored now would be lost.
const RX_SLOT_CLOSED: u8 = 2;
static RX_LEN: AtomicU8 = AtomicU8::new(0);
static RX_CRC_OK: AtomicBool = AtomicBool::new(false);
static RX_RSSI: AtomicI8 = AtomicI8::new(-127);
static LAST_TX_FRC_FLAGS: AtomicU32 = AtomicU32::new(0);
static EXPECTED_ACK_PENDING: AtomicBool = AtomicBool::new(false);
static EXPECTED_ACK_DSN: AtomicU8 = AtomicU8::new(0);
static SOFTWARE_ACK_TX_PENDING: AtomicBool = AtomicBool::new(false);
static SOFTWARE_ACK_PREARMED: AtomicBool = AtomicBool::new(false);
static SOFTWARE_ACK_PREARMED_DSN: AtomicU8 = AtomicU8::new(0);
static SOFTWARE_ACK_ENABLED: AtomicBool = AtomicBool::new(false);
static SOFTWARE_ACK_PAN_ID: AtomicU32 = AtomicU32::new(0xFFFF);
static SOFTWARE_ACK_SHORT_ADDRESS: AtomicU32 = AtomicU32::new(0xFFFF);
static SOFTWARE_ACK_EXTENDED_ADDRESS_LOW: AtomicU32 = AtomicU32::new(0);
static SOFTWARE_ACK_EXTENDED_ADDRESS_HIGH: AtomicU32 = AtomicU32::new(0);
static SOFTWARE_ACK_STARTED: AtomicU32 = AtomicU32::new(0);
static SOFTWARE_ACK_COMPLETED: AtomicU32 = AtomicU32::new(0);
static SOFTWARE_ACK_FAILED: AtomicU32 = AtomicU32::new(0);
static SOFTWARE_ACK_LAST_DSN: AtomicU8 = AtomicU8::new(0);
static SOFTWARE_ACK_LAST_RAC_STATE: AtomicU8 = AtomicU8::new(RAC_STATE_OFF as u8);

// ── Public types ────────────────────────────────────────────────

/// Radio configuration.
#[derive(Debug, Clone, Copy)]
pub struct RadioConfig {
    /// IEEE 802.15.4 channel (11–26).
    pub channel: u8,
    /// PAN ID for address filtering.
    pub pan_id: u16,
    /// Short address for address filtering.
    pub short_address: u16,
    /// Extended (IEEE) 64-bit address.
    pub extended_address: [u8; 8],
    /// TX power in dBm (clamped to -20..+19).
    pub tx_power: i8,
    /// Accept all frames regardless of address.
    pub promiscuous: bool,
}

impl Default for RadioConfig {
    fn default() -> Self {
        Self {
            channel: 11,
            pan_id: 0xFFFF,
            short_address: 0xFFFF,
            extended_address: [0u8; 8],
            tx_power: 0,
            promiscuous: false,
        }
    }
}

/// Radio driver error.
#[derive(Debug, Clone, Copy)]
pub enum RadioError {
    /// Channel busy (CCA failed).
    CcaFailure,
    /// TX hardware error.
    HardwareError,
    /// Frame too long or too short.
    InvalidFrame,
    /// CRC check failed on received frame.
    CrcError,
    /// Driver not initialized.
    NotInitialized,
    /// RX timeout — no frame received.
    RxTimeout,
}

/// Pure-Rust async radio driver for EFR32MG1P IEEE 802.15.4 mode.
pub struct Efr32Driver {
    config: RadioConfig,
    initialized: bool,
    /// RSSI (dBm) sampled by the last CCA, for energy detection.
    last_cca_rssi: i8,
}

impl Efr32Driver {
    /// Create and initialize a new EFR32 radio driver.
    ///
    /// Configures the radio for IEEE 802.15.4 (Zigbee) mode with the given
    /// settings. After this call the radio is ready for TX/RX.
    pub fn new(config: RadioConfig) -> Self {
        let mut drv = Self {
            config,
            initialized: false,
            last_cca_rssi: -128,
        };
        drv.init_hardware();
        drv
    }

    /// Emit a compact radio state snapshot for parity checks against a
    /// known-good firmware.
    pub fn debug_snapshot(&self, _tag: &str) {
        let _rac_status = reg_read(RAC_STATUS);
        let _rac_state = (_rac_status & RAC_STATUS_STATE_MASK) >> RAC_STATUS_STATE_SHIFT;
        let _rac_state_label = rac_state_label(_rac_state);

        efr32_trace!(
            "[EFR32][snap:{}] CMU_RADIOCLKEN0={:#010X} PROTIMER CTRL={:#010X} STATUS={:#010X} CNT={:#010X}/{:#010X}/{:#010X}",
            _tag,
            reg_read(CMU_RADIOCLKEN0),
            reg_read(PROTIMER_CTRL),
            reg_read(_PROTIMER_STATUS),
            reg_read(_PROTIMER_PRECNT),
            reg_read(_PROTIMER_BASECNT),
            reg_read(PROTIMER_WRAPCNT),
        );
        efr32_trace!(
            "[EFR32][snap:{}] RAC STATUS={:#010X} STATE={}({}) RXENS={} TXENS={} DEMODENS={} RXENSRCEN={:#010X}",
            _tag,
            _rac_status,
            _rac_state,
            _rac_state_label,
            u32::from(_rac_status & _RAC_STATUS_RXENS != 0),
            u32::from(_rac_status & _RAC_STATUS_TXENS != 0),
            u32::from(_rac_status & _RAC_STATUS_DEMODENS != 0),
            reg_read(_RAC_RXENSRCEN),
        );
        efr32_trace!(
            "[EFR32][snap:{}] SEQ STATUS={:#010X} CTRL={:#010X} SR0={:#010X} PHYINFO={:#010X} DYN_CHPWR={:#010X} R6={:#010X}",
            _tag,
            reg_read(RAC_SEQSTATUS),
            reg_read(SEQ_CONTROL_REG),
            reg_read(RAC_SR0),
            reg_read(SEQ_PHYINFO),
            reg_read(SEQ_DYNAMIC_CHPWR_TABLE),
            reg_read(_RAC_R6),
        );
        efr32_trace!(
            "[EFR32][snap:{}] FRC STATUS={:#010X} CTRL={:#010X} DFL={:#010X} WCNT={:#010X} CMP={:#010X}/{:#010X}/{:#010X}",
            _tag,
            reg_read(_FRC_STATUS),
            reg_read(FRC_CTRL),
            reg_read(FRC_DFLCTRL),
            reg_read(_FRC_WCNT),
            reg_read(FRC_WCNTCMP0),
            reg_read(_FRC_WCNTCMP1),
            reg_read(_FRC_WCNTCMP2),
        );
        efr32_trace!(
            "[EFR32][snap:{}] FRC IF={:#010X} IEN={:#010X} FCD={:#06X}/{:#06X}/{:#06X}/{:#06X} BUFFERMODE={:#X} SNIFFCTRL={:#X}",
            _tag,
            reg_read(FRC_IF),
            reg_read(FRC_IEN),
            reg_read(FRC_FCD0),
            reg_read(FRC_FCD1),
            reg_read(FRC_FCD2),
            reg_read(FRC_FCD3),
            reg_read(FRC_BUFFERMODE),
            reg_read(FRC_SNIFFCTRL),
        );
        efr32_trace!(
            "[EFR32][snap:{}] BUFC0 CTRL={:#X} ADDR={:#010X} WO/RO={:#X}/{:#X} STATUS={:#010X} THR={:#X}",
            _tag,
            reg_read(BUFC_BUF0_CTRL),
            reg_read(BUFC_BUF0_ADDR),
            reg_read(_BUFC_BUF0_WRITEOFFSET),
            reg_read(_BUFC_BUF0_READOFFSET),
            reg_read(_BUFC_BUF0_STATUS),
            reg_read(BUFC_BUF0_THRESHOLDCTRL),
        );
        efr32_trace!(
            "[EFR32][snap:{}] BUFC1 CTRL={:#X} ADDR={:#010X} WO/RO={:#X}/{:#X} STATUS={:#010X}; BUFC2 CTRL={:#X} STATUS={:#010X}",
            _tag,
            reg_read(BUFC_BUF1_CTRL),
            reg_read(BUFC_BUF1_ADDR),
            reg_read(_BUFC_BUF1_WRITEOFFSET),
            reg_read(_BUFC_BUF1_READOFFSET),
            reg_read(BUFC_BUF1_STATUS),
            reg_read(BUFC_BUF2_CTRL),
            reg_read(_BUFC_BUF2_STATUS),
        );
        efr32_trace!(
            "[EFR32][snap:{}] SYNTH_STATUS={:#010X} SYNTH_CHCTRL={:#010X} SYNTH_FREQ={:#010X} AGC_RSSI={:#010X}",
            _tag,
            reg_read(SYNTH_BASE + 0x000),
            reg_read(SYNTH_CHCTRL),
            reg_read(SYNTH_FREQ),
            reg_read(AGC_RSSI),
        );
    }

    // ── Hardware initialization ─────────────────────────────────

    /// Full radio initialization — order matches baremetal RADIO_Config():
    /// 1. Enable clocks
    /// 2. SetAndForgetWrite (RAC analog config) ← BEFORE sequencer!
    /// 3. Load sequencer + PROTIMER
    /// 4. FRC, MODEM, SYNTH, AGC, BUFC
    /// 5. Apply config (channel, power)
    fn init_hardware(&mut self) {
        self.enable_clocks();
        self.configure_rac(); // MUST be before sequencer load!
        self.configure_protimer();
        self.load_rac_sequences(); // Now RAC regs are set when seq runs
        self.configure_crc(); // CRC must be configured for FRC frame validation
        self.configure_frc();
        self.configure_modem();
        self.configure_bufc();
        self.configure_synth();
        self.configure_agc();
        self.apply_config();

        efr32_trace!("[INIT] before enable_radio_irqs");
        self.enable_radio_irqs();

        self.initialized = true;
        efr32_trace!("[INIT] starting RX");

        // Start RX NOW — all peripherals (CRC, FRC, MODEM, BUFC, SYNTH, AGC)
        // are fully configured. This is where the baremetal reference calls
        // radio_startrx().
        reg_write(RAC_IFPGACTRL, 0x0000_87E6); // Matches the working GSDK capture
        self.start_rx();

        // Wait for RX to come up
        for _ in 0..50_000u32 {
            core::hint::spin_loop();
        }

        // Debug: dump critical register values after init
        efr32_trace!("=== POST-INIT DUMP ===");
        efr32_trace!(
            "FRC: CTRL={:#X} RXCTRL={:#X} FECCTRL={:#X}",
            reg_read(FRC_CTRL),
            reg_read(FRC_RXCTRL),
            reg_read(FRC_FECCTRL)
        );
        efr32_trace!(
            "FRC: FCD0={:#X} FCD1={:#X} FCD2={:#X} FCD3={:#X}",
            reg_read(FRC_FCD0),
            reg_read(FRC_FCD1),
            reg_read(FRC_FCD2),
            reg_read(FRC_FCD3)
        );
        efr32_trace!(
            "RAC: CTRL={:#X} STATUS={:#X} SEQST={:#X}",
            reg_read(RAC_CTRL),
            reg_read(RAC_STATUS),
            reg_read(RAC_SEQSTATUS)
        );
        efr32_trace!(
            "RAC: R4={:#X} R5={:#X} R6={:#X} R7={:#X}",
            reg_read(RAC_BASE + 0x58),
            reg_read(RAC_BASE + 0x5C),
            reg_read(RAC_BASE + 0x60),
            reg_read(RAC_BASE + 0x64)
        );
        efr32_trace!(
            "SYNTH: FREQ={:#X} DIVCTRL={:#X} IFFREQ={:#X}",
            reg_read(SYNTH_FREQ),
            reg_read(SYNTH_DIVCTRL),
            reg_read(SYNTH_IFFREQ)
        );
        efr32_trace!(
            "SEQ: CTRL={:#X} TRANSITIONS={:#X} PHYINFO={:#X}",
            reg_read(SEQ_CONTROL_REG),
            reg_read(SEQ_TRANSITIONS),
            reg_read(SEQ_PHYINFO)
        );
        // Dump the radio CRC block, including STATUS(+4), CMD(+8, write-only),
        // INIT(+0x10), DATA(+0x14), and POLY(+0x18).
        efr32_trace!(
            "CRC @0x40082000: +0={:#X} +4={:#X} +8={:#X} +C={:#X} +10={:#X} +14={:#X} +18={:#X}",
            reg_read(CRC_BASE),
            reg_read(CRC_BASE + 0x004),
            reg_read(CRC_CMD),
            reg_read(CRC_BASE + 0x00C),
            reg_read(CRC_INIT),
            reg_read(CRC_BASE + 0x014),
            reg_read(CRC_POLY)
        );
        efr32_trace!(
            "RAC state={} ({})",
            self.rac_state(),
            rac_state_label(self.rac_state())
        );
        efr32_trace!("=== END DUMP ===");
    }

    /// Enable the NVIC lines used by the pure-Rust radio path.
    ///
    /// Without this the peripheral status bits are set, but the async TX/RX
    /// signals never fire because FRC/RAC/BUFC interrupts never reach the CPU.
    fn enable_radio_irqs(&self) {
        // Only enable lines that already have real handlers in this driver.
        // Enabling MODEM/AGC/PROTIMER/SYNTH here drops the core into
        // DefaultHandler during early radio bring-up.
        for irq in [IRQ_FRC_PRI, IRQ_FRC, IRQ_RAC_SEQ, IRQ_RAC_RSM, IRQ_BUFC] {
            nvic_clear_pending(irq);
            nvic_set_priority(irq, 2);
            nvic_enable(irq);
        }

        efr32_trace!(
            "efr32: NVIC ISER0={:#010X} ICPR0={:#010X}",
            reg_read(NVIC_ISER0),
            reg_read(NVIC_ICPR0),
        );
    }

    /// Initialize PROTIMER (Protocol Timer) — required by RAC sequencer.
    ///
    /// The PROTIMER provides timing for the radio state machine.
    /// Without it, the sequencer cannot schedule TX/RX warm-up
    /// and transitions, causing SEQSTATUS to go to DONE immediately.
    ///
    /// PROTIMER base = 0x40085000, clock from RADIOCLKEN0 bit 0.
    fn configure_protimer(&self) {
        // The original bare-metal values leave FRC_STATUS stuck at 0x1, with
        // ACTIVERXFCD never asserting. A capture from the working GSDK
        // firmware shows this protocol-timer state during active scan.
        reg_write(PROTIMER_CTRL, 0x0051_1102);
        reg_write(PROTIMER_PRECNTTOP, 0x0000_4BCD);
        reg_write(PROTIMER_WRAPCNTTOP, 0x7FFF_AAAA);

        // Enable WRAPCNTOF interrupt
        reg_write(PROTIMER_IEN, 1 << 2); // WRAPCNTOF = bit 2

        // Clear pending interrupts
        reg_write(PROTIMER_IFC, 0xFFFF_FFFF);

        // Start the timer (CMD bit 0 = START)
        reg_write(PROTIMER_CMD, 1);
    }

    /// Program the xg1 SEQ register block with the PHYINFO layout expected by
    /// the working IEEE 802.15.4 configurator output.
    fn configure_seq_phyinfo(&self) {
        let phyinfo = unsafe { &mut *SEQ_PHYINFO_WORDS.get() };
        phyinfo.copy_from_slice(&[
            0x0000_000D,
            0x006A_AAAA,
            0x0000_0000,
            SEQ_PHYINFO_FRAME_CODING.as_ptr() as u32,
            SEQ_PHYINFO_MISC_TABLE.as_ptr() as u32,
            0x0000_0000,
            0x00B7_1B00,
            0x0249_F000,
            0x001E_8480,
            0x0000_2004,
            0x0200_4924,
            0x0000_0000,
            0x0000_0000,
            0x0000_0000,
            0x0000_0000,
            0x0000_0000,
            0x001E_8480,
            0x0000_0000,
            0x0000_0000,
        ]);

        reg_write(SEQ_DYNAMIC_CHPWR_TABLE, 0);
        reg_write(SEQ_PHYINFO, phyinfo.as_ptr() as u32);
        reg_write(SEQ_MISC, 0);
        reg_write(SEQ_SYNTHLPFCTRLRX, 0x0003_C000);
        reg_write(SEQ_SYNTHLPFCTRLTX, 0x0003_C00E);
    }

    /// Load RAC sequencer microcode into RAM.
    ///
    /// The RAC radio sequencer runs a custom instruction set from RAM.
    /// This blob was dumped from a working RAIL firmware and contains
    /// the TX/RX state machine programs. The sequencer is essential —
    /// RAC_CMD_TXEN/RXEN trigger the sequencer to coordinate SYNTH
    /// calibration, PA enable, FRC TX/RX, and return to idle.
    fn load_rac_sequences(&self) {
        // 1. Halt sequencer
        reg_write(RAC_SEQCMD, RAC_SEQCMD_HALT);

        // 2. Clear ALL 4KB of sequencer RAM
        for i in 0..1024u32 {
            reg_write(0x2100_0000 + i * 4, 0);
        }

        let _ = reg_read(RAC_STATUS);

        // 3. Set vector address + compact mode
        reg_write(RAC_VECTADDR, 0x2100_0000);
        reg_write(RAC_SEQCTRL, 1); // COMPACT

        // 4. Load microcode (955 words = 3820 bytes)
        let seq_data = &super::rac_seq::RAC_SEQ_DATA;
        for (i, &word) in seq_data.iter().enumerate() {
            reg_write(0x2100_0000 + (i as u32) * 4, word);
        }

        // 5. Set R6 pointer
        reg_write(_RAC_R6, 0x2100_0FCC);

        // 6. Clear variable areas
        for addr in (0x2100_0F6Cu32..=0x2100_0FFCu32).step_by(4) {
            reg_write(addr, 0);
        }
        for addr in (0x2100_0EFCu32..0x2100_0F6Cu32).step_by(4) {
            reg_write(addr, 0);
        }

        // 7. RESUME
        efr32_trace!("[SEQ] pre-resume");
        reg_write(RAC_SEQCMD, RAC_SEQCMD_RESUME);
        efr32_trace!("[SEQ] resumed, writing SRs");
        reg_write(RAC_SR0, 0);
        reg_write(_RAC_SR1, 0);
        reg_write(_RAC_SR2, 0);
        efr32_trace!("[SEQ] SRs written, spinning");

        for _ in 0..50_000u32 {
            core::hint::spin_loop();
        }
        efr32_trace!("[SEQ] spin done");

        let _seqst = reg_read(RAC_SEQSTATUS);
        efr32_trace!("efr32: SEQ {} words, SEQST={:#X}", seq_data.len(), _seqst);

        // 8. Set variables
        reg_write(SEQ_CONTROL_REG, reg_read(SEQ_CONTROL_REG) | 0x08);

        reg_write(SEQ_RX_WARMTIME, RX_WARM_TICKS);
        reg_write(SEQ_TX_WARMTIME, TX_WARM_TICKS | (TX_PRE_TICKS << 16));
        reg_write(SEQ_RX_TX_TIME, TX_WARM_TICKS | (TX_PRE_TICKS << 16));
        reg_write(SEQ_TX_RX_TIME, RX_WARM_TICKS);
        reg_write(SEQ_TX_TX_TIME, TX_WARM_TICKS | (TX_PRE_TICKS << 16));
        reg_write(SEQ_RXFRAME_TX_TIME, TX_WARM_TICKS | (TX_PRE_TICKS << 16));
        reg_write(SEQ_RX_SEARCHTIME, 0);
        reg_write(SEQ_TX_RX_SEARCHTIME, 0);

        // Keep RX active after RX/TX success or failure.
        reg_write(SEQ_TRANSITIONS, 0x0202_0202);

        self.configure_seq_phyinfo();

        for _ in 0..50_000u32 {
            core::hint::spin_loop();
        }
        efr32_trace!(
            "efr32: after seq load: SEQST={:#X} RAC={:#X}",
            reg_read(RAC_SEQSTATUS),
            reg_read(RAC_STATUS)
        );
    }

    /// Enable peripheral clocks for all radio blocks via CMU.
    ///
    /// CRITICAL: EFR32 CMU register offsets differ from other ARM chips!
    /// From CMSIS efr32fg1v_cmu.h TypeDef struct:
    ///   OSCENCMD   = 0x060 (oscillator enable command)
    ///   HFCLKSEL   = 0x074 (HF clock source select)
    ///   STATUS     = 0x090 (clock status)
    ///   HFBUSCLKEN0 = 0x0B0 (bus clock enables)
    ///   HFPERCLKEN0 = 0x0C0 (peripheral clock enables)
    ///   RADIOCLKEN0 = 0x0C8 (radio peripheral clock enables!)
    fn enable_clocks(&self) {
        // 1. Enable HFXO (38.4 MHz crystal)
        //    OSCENCMD: bit 2 = HFXOEN (from CMSIS: _CMU_OSCENCMD_HFXOEN_SHIFT = 2)
        reg_write(CMU_OSCENCMD, 1 << 2);

        // 2. Wait for HFXO ready
        //    STATUS: bit 3 = HFXORDY (from CMSIS: _CMU_STATUS_HFXORDY_SHIFT = 3)
        let mut ready = false;
        for _ in 0..500_000u32 {
            if reg_read(CMU_STATUS) & (1 << 3) != 0 {
                ready = true;
                break;
            }
            core::hint::spin_loop();
        }
        if !ready {
            log::warn!("efr32: HFXO did not become ready!");
        }

        // 3. Switch HFCLK source to HFXO
        //    HFCLKSEL: write 2 = HFXO
        reg_write(CMU_HFCLKSEL, 2);

        // 4. Enable all radio peripheral clocks via RADIOCLKEN0 (0x0C8)
        //    Bits 0-8: PROTIMER, ?, CRC, FRC, RAC, MODEM, SYNTH, AGC, BUFC
        //    Set all 10 bits (0x3FF) to enable everything
        reg_write(CMU_RADIOCLKEN0, 0x3FF);

        // 5. Enable HFPERCLK for GPIO/Timer
        let val = reg_read(CMU_HFPERCLKEN0);
        reg_write(CMU_HFPERCLKEN0, val | 1);

        // 6. Enable HFBUSCLK for GPIO
        let val = reg_read(CMU_HFBUSCLKEN0);
        reg_write(CMU_HFBUSCLKEN0, val | (1 << 1)); // GPIO

        log::info!(
            "efr32: clocks enabled, STATUS={:#010X}, RADIOCLKEN0={:#010X}",
            reg_read(CMU_STATUS),
            reg_read(CMU_RADIOCLKEN0)
        );
    }

    /// Configure RAC (Radio Controller) for 802.15.4 operation.
    ///
    /// Register values from CMSIS efr32fg1v_rac.h and baremetal reference.
    /// Uses named register constants at verified CMSIS offsets.
    fn configure_rac(&self) {
        // Reset RAC to known state
        reg_write(RAC_CMD, RAC_CMD_TXDIS | RAC_CMD_RXDIS);

        // Wait for radio to reach idle/off state
        for _ in 0..10_000u32 {
            let state = (reg_read(RAC_STATUS) >> RAC_STATUS_STATE_SHIFT) & 0x0F;
            if state <= 1 {
                break;
            }
            core::hint::spin_loop();
        }

        // CTRL (0x00C): Enable active/PA/LNA polarities
        // CTRL (0x00C): ACTIVEPOL | PAENPOL | LNAENPOL
        // Bit 0 = FORCEDISABLE — must be 0! (was 1 = radio force-disabled!)
        reg_write(RAC_CTRL, 0x0000_0380);

        // SYNTHREGCTRL (0x09C): from reference dump = 0x0363_6D80
        reg_write(RAC_SYNTHREGCTRL, 0x0363_6D80);

        // VCOCTRL (0x0A0): from reference dump = 0x0F00_277A
        reg_write(RAC_VCOCTRL, 0x0F00_277A);

        // LNAMIXCTRL (0x0FC): from reference dump = 0x00000000
        reg_write(RAC_BASE + 0x0FC, 0x0000_0000);

        // LNAMIXCTRL1 (0x134): active-scan GSDK runtime value.
        reg_write(RAC_BASE + 0x134, 0x0030_1F19);

        // IFPGACTRL (0x138): from reference dump = 0x000087E6
        reg_write(RAC_IFPGACTRL, 0x0000_87E6);

        // IFPGACAL (0x13C): runtime value from the working GSDK active-scan
        // capture. The earlier bare-metal-derived value left the RX path
        // alive enough for RSSI but still not framing packets.
        reg_write(RAC_BASE + 0x13C, 0x0000_08E0);

        // IFFILTCTRL (0x140): from reference dump = 0x0088006D
        reg_write(RAC_IFFILTCTRL, 0x0088_006D);

        // IFADCCTRL (0x144): IF ADC configuration.
        reg_write(RAC_IFADCCTRL, 0x0115_E6C0);

        // IFADCCAL (0x148): enable IF ADC RC calibration.
        reg_write(RAC_BASE + 0x148, 0x0000_0010);

        // PA registers — values from ACTIVE reference dump (not sleeping!)
        reg_write(RAC_BASE + 0x0F4, 0x0000_1000); // RFENCTRL — RF front-end enable!
        reg_write(RAC_BASE + 0x100, 0x0000_000C); // PACTRL0 (ref=0x0C, was 0x04)
        reg_write(RAC_BASE + 0x104, 0x0104_D700); // PAPKDCTRL
        reg_write(RAC_BASE + 0x108, 0x0000_0485); // PABIASCTRL0 (ref=0x485, was 0x400484!)
        reg_write(RAC_BASE + 0x10C, 0x0002_4525); // PABIASCTRL1
        reg_write(RAC_BASE + 0x150, 0x001E_0044); // PACTUNECTRL

        // Sub-GHz PA registers
        reg_write(RAC_BASE + 0x110, 0x0000_0000); // SGRFENCTRL0
        reg_write(RAC_BASE + 0x114, 0x0186_DB00); // SGLNAMIXCTRL
        reg_write(RAC_BASE + 0x118, 0x4000_0008); // SGPACTRL0
        reg_write(RAC_BASE + 0x11C, 0x0108_D700); // SGPAPKDCTRL
        reg_write(RAC_BASE + 0x120, 0x0700_0444); // SGPABIASCTRL0
        reg_write(RAC_BASE + 0x124, 0x0008_4523); // SGPABIASCTRL1

        // RFBIASCAL (0x130)
        reg_write(RAC_BASE + 0x130, 0x0025_1504);

        // AUXCTRL (0x0C0): from reference dump = 0x01360010
        reg_write(RAC_BASE + 0x0C0, 0x0136_0010);

        // RAC interrupt enable — the sequencer needs specific RAC interrupts
        reg_write(RAC_BASE + 0x020, 0x002C_0004); // IEN from reference

        // HFXO retiming control.
        reg_write(RAC_BASE + 0x030, 0x0000_0760); // HFXORETIMECTRL

        // Sequencer prescaler — controls timing resolution.
        // Reference value = 0x07. Without this, sequencer timing is off.
        reg_write(RAC_BASE + 0x084, 0x0000_0007); // PRESC

        // Additional RAC registers from the working active-scan capture.
        reg_write(RAC_BASE + 0x048, 0x0000_008C); // R0
        reg_write(RAC_BASE + 0x054, 0x0000_0004); // R3
        reg_write(RAC_BASE + 0x06C, 0x0000_0001); // WAITMASK
        reg_write(RAC_BASE + 0x070, 0x0000_0001); // WAITSNSH

        // Clear force-disable if set
        let ctrl = reg_read(RAC_CTRL);
        if ctrl & RAC_CTRL_FORCEDISABLE != 0 {
            reg_write(RAC_CTRL, ctrl & !RAC_CTRL_FORCEDISABLE);
        }

        // Clear pending IRQs
        reg_write(RAC_IFC, 0xFFFF_FFFF);
    }

    /// Configure BUFC (Buffer Controller) with RAM buffer addresses.
    ///
    /// BUFC requires static RAM buffers for TX (BUF0), RX (BUF1), and the RX
    /// packet queue / metadata path (BUF2). Leaving BUF2 disabled matches the
    /// observed "RX path active but no frames ever reach BUFC" failure mode.
    fn configure_bufc(&self) {
        // Buffer 0 = TX FIFO
        let tx_addr = BUFC_TX_RAM.get() as u32;
        reg_write(BUFC_BUF0_CTRL, BUFC_BUF0_CTRL_GSDK);
        reg_write(BUFC_BUF0_ADDR, tx_addr);
        reg_write(BUFC_BUF0_THRESHOLDCTRL, BUFC_BUF0_THRESHOLD_GSDK);
        reg_write(BUFC_BUF0_CMD, 1); // clear

        // Buffer 1 = RX FIFO
        let rx_addr = BUFC_RX_RAM.get() as u32;
        reg_write(BUFC_BUF1_CTRL, BUFC_BUF1_CTRL_GSDK);
        reg_write(BUFC_BUF1_ADDR, rx_addr);
        reg_write(BUFC_BUF1_THRESHOLDCTRL, BUFC_BUF1_THRESHOLD_GSDK);
        reg_write(BUFC_BUF1_CMD, 1); // clear

        // Buffer 2 = RX packet queue / appended metadata
        let rx_meta_addr = BUFC_RX_META_RAM.get() as u32;
        reg_write(BUFC_BUF2_CTRL, BUFC_BUF2_CTRL_GSDK);
        reg_write(BUFC_BUF2_ADDR, rx_meta_addr);
        reg_write(BUFC_BUF2_THRESHOLDCTRL, BUFC_BUF2_THRESHOLD_GSDK);
        reg_write(BUFC_BUF2_CMD, 1);

        reg_write(BUFC_IFC, 0xFFFF_FFFF);

        log::info!(
            "efr32: BUFC configured, TX@{:#010X} RX@{:#010X} META@{:#010X}",
            tx_addr,
            rx_addr,
            rx_meta_addr
        );
    }

    /// Configure CRC peripheral for IEEE 802.15.4 CRC-16-CCITT.
    ///
    /// CRC base = 0x40082000 (separate from BUFC at 0x40081000).
    /// The FRC uses this CRC engine when CALCCRC/INCLUDECRC are set in FCD.
    /// Without configuring CRC, all received frames fail CRC validation
    /// and are silently dropped by the FRC — no RXDONE interrupt fires.
    fn configure_crc(&self) {
        // Radio CRC peripheral at 0x40082000. This is the radio CRC block,
        // whose CMD register is at +0x008 (not the GPCRC +0x004 layout).
        // IEEE 802.15.4 CRC-16/CCITT:
        //   Polynomial: 0x1021 → bit-reflected for LSB-first = 0x8408
        //   Seed: 0x0000
        //   CTRL = 0x0704 (from reference firmware register dump):
        //     bits[10:8] = 7 → BITSPERWORD = 8 bits/word
        //     bit[2]     = 1 → CRCWIDTH encoding for 16-bit CRC
        reg_write(CRC_CTRL, 0x0000_0704);
        reg_write(CRC_INIT, 0x0000_0000);
        reg_write(CRC_POLY, 0x0000_8408);

        // CMD bit 0 = INIT → load seed value into CRC accumulator
        reg_write(CRC_CMD, 0x0000_0001);
    }

    /// Configure FRC (Frame Controller) for IEEE 802.15.4 frame format.
    ///
    /// Register offsets from CMSIS TypeDef. Values for 802.15.4:
    /// - CTRL: BITSPERWORD=7 (8 bits/word)
    /// - FCD0/FCD2: first variable-length descriptor, WORDS=0, SKIPWHITE
    /// - FCD1/FCD3: remaining words, INCLUDECRC | CALCCRC | SKIPWHITE
    fn configure_frc(&self) {
        // ALL values from the running RAIL reference firmware dump.

        // DFLCTRL at 0x004: Dynamic Frame Length control for RX
        // CRITICAL for RX: tells FRC how to extract frame length from PHR.
        // Reference value = 0x00148001 (SINGLEBYTE mode, 7-bit length field)
        // Without this, FRC can't delimit received frames!
        reg_write(FRC_DFLCTRL, 0x0014_8001);

        // MAXLENGTH at 0x008: max frame length for RX = 127 bytes (802.15.4)
        // Without this, FRC may reject or truncate received frames.
        reg_write(FRC_BASE + 0x008, 0x0000_007F);

        // CTRL at 0x040: reference = 0x7A0
        reg_write(FRC_CTRL, 0x0000_07A0);
        // RXCTRL at 0x044: reference = 0x68
        reg_write(FRC_RXCTRL, 0x0000_0068);
        // Normal FCD/BUFC path uses reset BUFFERMODE=0. The 0x17F8 runtime
        // capture belongs to SNIFFCTRL at +0x07C, not BUFFERMODE at +0x070.
        reg_write(FRC_BUFFERMODE, 0x0000_0000);
        reg_write(FRC_SNIFFCTRL, 0x0000_17F8);
        // TRAILRXDATA at 0x04C: reference = 0x1B
        reg_write(FRC_TRAILRXDATA, 0x0000_001B);
        // FECCTRL at 0x034: reference = 0x0
        reg_write(FRC_FECCTRL, 0x0000_0000);
        // BLOCKRAMADDR at 0x038: clear
        reg_write(FRC_BLOCKRAMADDR, 0x0000_0000);
        // CONVRAMADDR at 0x03C: clear
        reg_write(FRC_CONVRAMADDR, 0x0000_0000);

        // Frame Control Descriptors from reference dump:
        // FCD0 (TX): 0x4000 = buffer=0, words=0, SKIPWHITE
        reg_write(FRC_FCD0, 0x0000_4000);
        // FCD1: 0x4CFF = buffer=0, words=0xFF, INCLUDECRC + CALCCRC + SKIPWHITE
        reg_write(FRC_FCD1, 0x0000_4CFF);
        // FCD2 (RX): 0x4100 = buffer=1, words=0, SKIPWHITE
        reg_write(FRC_FCD2, 0x0000_4100);
        // FCD3: 0x4DFF = buffer=1, words=0xFF, INCLUDECRC + CALCCRC + SKIPWHITE
        reg_write(FRC_FCD3, 0x0000_4DFF);

        // Clear all pending FRC interrupt flags
        reg_write(FRC_IFC, 0xFFFF_FFFF);
        // Interrupt after the complete extended destination is available.
        // The early IRQ pre-arms TX while RX is still in progress.
        reg_write(_FRC_WCNTCMP1, 0);
        reg_write(_FRC_WCNTCMP2, 14);

        // RXOF must be enabled — the IRQ handler checks for it to signal
        // RX errors, but it won't fire unless enabled in IEN.
        reg_write(
            FRC_IEN,
            FRC_IF_TXDONE
                | _FRC_IF_TXABORTED
                | _FRC_IF_TXUF
                | FRC_IF_RXDONE
                | FRC_IF_FRAMEERROR
                | FRC_IF_RXOF
                | FRC_IF_WCNTCMP2,
        );
    }

    /// Configure MODEM for IEEE 802.15.4 O-QPSK modulation at 250 kbps.
    ///
    /// Register values from a working RAIL-based firmware on EFR32MG1P.
    /// Configures O-QPSK with half-sine pulse shaping, 2 Mchip/s chip rate,
    /// 62.5 ksym/s symbol rate, DSSS spreading (32 chips/symbol).
    ///
    /// CMSIS: offsets 0x000–0x010 are read-only status registers (STATUS,
    /// TIMDETSTATUS, FREQOFFSET, AFCADJRX, AFCADJTX). We start writing
    /// at MIXCTRL (0x014) — the first read-write register.
    fn configure_modem(&self) {
        // MODEM writable registers from MIXCTRL (0x14) through ROUTELOC1 (0x78)
        // = 26 words. Values from RAIL reference firmware dump at 0x40086014.
        static MODEM_REGS: [u32; 26] = [
            0x0000_0010, // [0x14] MIXCTRL
            0x0413_F920, // [0x18] CTRL0
            0x0052_C007, // [0x1C] CTRL1
            0x0000_0000, // [0x20] CTRL2
            0x0000_0000, // [0x24] CTRL3
            0x0300_0000, // [0x28] CTRL4
            0x0000_0000, // [0x2C] CTRL5
            0x00FF_0264, // [0x30] TXBR
            0x0000_08A2, // [0x34] RXBR
            0x0000_0001, // [0x38] CF
            0x0008_07B0, // [0x3C] PRE
            0x0000_00A7, // [0x40] SYNC0 (802.15.4 SFD = 0xA7)
            0x0000_0000, // [0x44] SYNC1
            0x0AC0_0141, // [0x48] TIMING
            0x744A_C39B, // [0x4C] DSSS0
            0x0000_03F0, // [0x50] MODINDEX
            0x0000_0000, // [0x54] AFC
            0x0000_0000, // [0x58] AFCADJLIM (ref=0x0)
            0x3010_0101, // [0x5C] SHAPING0 (ref=0x30100101)
            0x7F7F_7050, // [0x60] SHAPING1 (ref=0x7F7F7050)
            0x0000_0000, // [0x64] SHAPING2 (ref=0x0)
            0x0000_0500, // [0x68] RAMPCTRL (ref=0x500)
            0x00F0_0000, // [0x6C] RAMPLEV
            0x0000_0000, // [0x70] ROUTEPEN
            0x0000_0000, // [0x74] ROUTELOC0
            0x0000_0000, // [0x78] ROUTELOC1
        ];

        for (i, &val) in MODEM_REGS.iter().enumerate() {
            reg_write(MODEM_BASE + 0x14 + (i as u32) * 4, val);
        }

        // DCCOMP (0x098): DC offset compensation for RX.
        reg_write(MODEM_BASE + 0x098, 0x0000_0033);

        // CRITICAL: Enable MODEM DC calibration via RAC_SR3 bit 0.
        // VDowbensky MODEM_init() calls MODEM_DccalEnable() = RAC->SR3 |= 1.
        // Without this, the demodulator can't extract the signal from DC offset
        // — RSSI shows energy but no frames are ever detected!
        let sr3 = reg_read(_RAC_SR3);
        reg_write(_RAC_SR3, sr3 | 0x0000_0001);

        // MODEM RAM (0x400-0x43C): DSSS correlation lookup table.
        // CRITICAL FOR RX: the O-QPSK demodulator uses this table to
        // despread the received chip sequence into 4-bit symbols.
        // Without it, the MODEM cannot decode ANY 802.15.4 frames!
        // Values from reference firmware (halted CPU read).
        static MODEM_RAM: [u32; 16] = [
            0x60, 0x14, 0x77, 0x54, 0x58, 0x07, 0x37, 0x43, 0x7C, 0x56, 0x15, 0xAB, 0x68, 0x2C,
            0x34, 0x30,
        ];
        for (i, &val) in MODEM_RAM.iter().enumerate() {
            reg_write(MODEM_BASE + 0x400 + (i as u32) * 4, val);
        }
    }

    /// Configure SYNTH (Frequency Synthesizer) for 2.4 GHz 802.15.4 channels.
    ///
    /// CMSIS layout: STATUS(0x00), CMD(0x04), CTRL(0x08), CALCTRL(0x0C),
    /// reserved(0x10-0x020), VCDACCTRL(0x24), reserved(0x28),
    /// FREQ(0x2C), IFFREQ(0x30), DIVCTRL(0x34), CHCTRL(0x38), CHSP(0x3C).
    ///
    /// Base frequency: 2405 MHz (channel 11), channel spacing: 5 MHz.
    /// Channels 11–26 → 2405–2480 MHz.
    fn configure_synth(&self) {
        // All values from a working RAIL-based 802.15.4 firmware dump.
        //
        // CRITICAL: RAIL programs SYNTH_FREQ directly for each channel,
        // NOT using CHCTRL/CHSP. FREQ encodes the full VCO frequency.
        // Formula: FREQ = freq_hz * lodiv * 524288 / HFXO_hz

        // SYNTH_CTRL: dithering and lock threshold (from reference)
        reg_write(SYNTH_CTRL, 0x0000_AC3F);

        // SYNTH_CALCTRL (0x00C): calibration control
        reg_write(SYNTH_BASE + 0x00C, 0x0004_2801);

        // SYNTH_VCDACCTRL (0x024)
        reg_write(SYNTH_BASE + 0x024, 0x0000_0023);

        // SYNTH_FREQ: initial = channel 11 = 2405 MHz
        // 2405e6 * 1 * 524288 / 38400000 = 32836267 = 0x01F50AAB
        reg_write(SYNTH_FREQ, 0x01F5_0AAB);

        // SYNTH_IFFREQ: IF frequency + LOSIDE bit (from reference dump)
        // Ref value: 0x00104924 (LOSIDE=1, IFFREQ=0x4924)
        reg_write(SYNTH_IFFREQ, 0x0010_4924);

        // SYNTH_DIVCTRL: lodiv=1 for 2.4 GHz
        // Ref value: 0x01 (divC=1, divA=divB=0 → lodiv=1)
        reg_write(SYNTH_DIVCTRL, 0x0000_0001);

        // SYNTH_CHCTRL: channel 0 (will be set by set_channel)
        reg_write(SYNTH_CHCTRL, 0);

        // SYNTH_CHSP: channel spacing (15 from reference — RAIL uses direct FREQ)
        reg_write(SYNTH_CHSP, 0x0000_000F);

        // Match the reference synth retime path on xG1.
        // Bit 0 enables MODEM DC calibration, bit 2 enables DCDC retime.
        let sr3 = reg_read(_RAC_SR3);
        reg_write(_RAC_SR3, sr3 | 0x0000_0004);

        // SYNTH_VCOGAIN (0x050)
        reg_write(SYNTH_BASE + 0x050, 0x0000_0029);
    }

    /// Configure AGC (Automatic Gain Control) for 802.15.4 reception.
    ///
    /// All values from the working RAIL firmware dump.
    /// CMSIS: STATUS0-FRAMERSSI (0x00-0x0C) are RO, CTRL0 starts at 0x14.
    fn configure_agc(&self) {
        // Values directly from the working active-scan firmware dump.
        reg_write(AGC_BASE + 0x14, 0x0000_E0FA); // CTRL0
        reg_write(AGC_BASE + 0x18, 0x0000_18E7); // CTRL1
        reg_write(AGC_BASE + 0x1C, 0x8284_0000); // CTRL2
        reg_write(AGC_BASE + 0x20, 0x0000_0000); // RSSISTEPTHR (ref=0)
        reg_write(AGC_BASE + 0x24, 0x0000_0082); // IFPEAKDET
        reg_write(AGC_BASE + 0x28, 0x0180_0000); // MANGAIN

        // Gain table entries (from reference dump at 0x48-0x78)
        reg_write(AGC_BASE + 0x48, 0x0000_3D3C); // GAINRANGE
        reg_write(AGC_BASE + 0x4C, 0x0000_19BC); // GAININDEX
        reg_write(AGC_BASE + 0x50, 0x0CA8_6543); // SLICECODE
        reg_write(AGC_BASE + 0x54, 0x0654_3210); // ATTENCODE1
        reg_write(AGC_BASE + 0x58, 0x18B5_2507); // ATTENCODE2
        reg_write(AGC_BASE + 0x5C, 0x2518_3DCD); // ATTENCODE3
        reg_write(AGC_BASE + 0x60, 0x0000_0000); // GAINERROR1
        reg_write(AGC_BASE + 0x64, 0x0000_0000); // GAINERROR2
        reg_write(AGC_BASE + 0x68, 0x0000_0000); // GAINERROR3
        reg_write(AGC_BASE + 0x70, 0x0001_0103); // GAINSTEPLIM
        reg_write(AGC_BASE + 0x74, 0x0000_0442); // LOOPDEL
        reg_write(AGC_BASE + 0x78, 0x0055_2300); // MININDEX
    }

    /// Set TX power via RAC PA registers.
    ///
    /// Reference firmware values at RAC 0x100-0x15C for PA configuration.
    fn set_tx_power(&self, _dbm: i8) {
        // PA registers from ACTIVE reference dump
        reg_write(RAC_BASE + 0x100, 0x0000_000C); // PACTRL0
        reg_write(RAC_BASE + 0x108, 0x0000_0485); // PABIASCTRL0

        // The xG1 sequencer drives the effective PA level through its shadow
        // variables in the 0x21000FC0 window, not only through the RAC PACTRL
        // registers. Leaving these at zero lets the TX state machine run while
        // the PA stays effectively unconfigured.
        let pa_level = encode_pa_dbm(self.config.tx_power);
        let pa_slices = (reg_read(SEQ_PA_SLICES) & 0xE0C0_3FFF) | encode_pa_slices(pa_level);
        reg_write(SEQ_PA_SLICES, pa_slices);
        reg_write(SEQ_TX_PA_CTUNE, encode_pa_ctune(7));
        reg_write(SEQ_RX_PA_CTUNE, encode_pa_ctune(13));
    }

    /// Set RF channel for IEEE 802.15.4.
    ///
    /// Channels 11–26 map to center frequencies 2405–2480 MHz (5 MHz spacing).
    /// Programs SYNTH_FREQ directly (same approach as RAIL library).
    fn set_channel(&self, channel: u8) {
        let ch = channel.clamp(11, 26);
        let freq_mhz = 2405u32 + (ch as u32 - 11) * 5;

        // FREQ = freq_hz * lodiv * 524288 / HFXO_hz
        // lodiv=1, HFXO=38400000
        // FREQ = freq_mhz * 1000000 * 524288 / 38400000
        //      = freq_mhz * 524288000 / 38400
        //      = freq_mhz * 13652 + freq_mhz * 8 / 38400 * 1000000
        // Simplified: FREQ = freq_mhz * 13653 + (freq_mhz * 2048 / 75)
        // Actually just use 64-bit math:
        let freq_reg = (freq_mhz as u64 * 1_000_000 * 524_288 / 38_400_000) as u32;
        reg_write(SYNTH_FREQ, freq_reg);

        // Short delay for PLL lock (~50µs)
        for _ in 0..5_000u32 {
            core::hint::spin_loop();
        }
    }

    /// Apply current configuration to hardware.
    fn apply_config(&self) {
        self.set_channel(self.config.channel);
        self.set_tx_power(self.config.tx_power);
        self.apply_ack_filter();
    }

    /// Publish the software-ACK destination filter to the FRC IRQ.
    fn apply_ack_filter(&self) {
        SOFTWARE_ACK_ENABLED.store(!self.config.promiscuous, Ordering::Release);
        SOFTWARE_ACK_PAN_ID.store(self.config.pan_id as u32, Ordering::Release);
        SOFTWARE_ACK_SHORT_ADDRESS.store(self.config.short_address as u32, Ordering::Release);
        SOFTWARE_ACK_EXTENDED_ADDRESS_LOW.store(
            u32::from_le_bytes([
                self.config.extended_address[0],
                self.config.extended_address[1],
                self.config.extended_address[2],
                self.config.extended_address[3],
            ]),
            Ordering::Release,
        );
        SOFTWARE_ACK_EXTENDED_ADDRESS_HIGH.store(
            u32::from_le_bytes([
                self.config.extended_address[4],
                self.config.extended_address[5],
                self.config.extended_address[6],
                self.config.extended_address[7],
            ]),
            Ordering::Release,
        );

        // Address filtering and immediate ACK generation are owned by the
        // FRC IRQ for this public sequencer revision.
    }

    /// Get current radio configuration.
    pub fn config(&self) -> &RadioConfig {
        &self.config
    }

    /// Update radio configuration.
    pub fn update_config(&mut self, update_fn: impl FnOnce(&mut RadioConfig)) {
        update_fn(&mut self.config);
        if self.initialized {
            self.apply_config();
        }
    }

    /// Retune the synthesizer (with its PLL settle spin) only when `channel`
    /// differs from the current configuration. Returns whether it changed.
    pub fn retune(&mut self, channel: u8) -> bool {
        if self.config.channel == channel {
            return false;
        }
        self.config.channel = channel;
        if self.initialized {
            self.set_channel(channel);
        }
        true
    }

    /// Reprogram the PA only when `dbm` differs from the current setting.
    pub fn set_power(&mut self, dbm: i8) {
        if self.config.tx_power != dbm {
            self.config.tx_power = dbm;
            if self.initialized {
                self.set_tx_power(dbm);
            }
        }
    }

    /// Update the FRC-IRQ software-ACK filter without touching the
    /// synthesizer or PA.
    pub fn set_ack_filter(
        &mut self,
        promiscuous: bool,
        pan_id: u16,
        short_address: u16,
        extended_address: [u8; 8],
    ) {
        self.config.promiscuous = promiscuous;
        self.config.pan_id = pan_id;
        self.config.short_address = short_address;
        self.config.extended_address = extended_address;
        self.apply_ack_filter();
    }

    #[inline(always)]
    fn rac_state(&self) -> u32 {
        (reg_read(RAC_STATUS) & RAC_STATUS_STATE_MASK) >> RAC_STATUS_STATE_SHIFT
    }

    fn wait_for_radio_off(&self, iterations: u32) -> bool {
        for iteration in 0..iterations {
            let state = self.rac_state();
            if state == RAC_STATE_OFF {
                return true;
            }
            if state == RAC_STATE_RXOVERFLOW && iteration & 0x3FF == 0 {
                reg_write(
                    RAC_CMD,
                    RAC_CMD_CLEARRXOVERFLOW | RAC_CMD_CLEARTXEN | RAC_CMD_TXDIS | RAC_CMD_RXDIS,
                );
            }
            core::hint::spin_loop();
        }
        false
    }

    fn clear_radio_buffers(&self) {
        EXPECTED_ACK_PENDING.store(false, Ordering::Release);
        SOFTWARE_ACK_TX_PENDING.store(false, Ordering::Release);
        SOFTWARE_ACK_PREARMED.store(false, Ordering::Release);
        reg_write(BUFC_BUF0_CMD, 1);
        reg_write(BUFC_BUF1_CMD, 1);
        reg_write(BUFC_BUF2_CMD, 1);
        reg_write(BUFC_IFC, 0xFFFF_FFFF);
    }

    /// Stop every software radio source and leave RAC/FRC/BUFC in a bounded,
    /// known idle state. xG1 RXOVERFLOW (state 6) requires an explicit
    /// CLEARRXOVERFLOW command; TXDIS alone cannot recover it.
    fn force_radio_idle(&self) -> bool {
        for _ in 0..100_000 {
            if !SOFTWARE_ACK_TX_PENDING.load(Ordering::Acquire) {
                break;
            }
            core::hint::spin_loop();
        }

        reg_write(SEQ_CONTROL_REG, reg_read(SEQ_CONTROL_REG) | 0x20);
        reg_write(_RAC_RXENSRCEN, reg_read(_RAC_RXENSRCEN) & !0x02);
        reg_write(FRC_CMD, FRC_CMD_RXABORT);

        let clear_cmd = RAC_CMD_CLEARTXEN
            | RAC_CMD_TXDIS
            | RAC_CMD_RXDIS
            | if self.rac_state() == RAC_STATE_RXOVERFLOW {
                RAC_CMD_CLEARRXOVERFLOW
            } else {
                0
            };
        reg_write(RAC_CMD, clear_cmd);
        self.clear_radio_buffers();

        let mut idle = self.wait_for_radio_off(100_000);
        if !idle {
            // Last-resort bounded recovery. FORCEDISABLE is the documented
            // xG1 RAC kill switch; clearing it with all enable sources removed
            // leaves the radio off rather than immediately restarting RX.
            let configured_ctrl = reg_read(RAC_CTRL) & !RAC_CTRL_FORCEDISABLE;
            reg_write(RAC_CTRL, configured_ctrl | RAC_CTRL_FORCEDISABLE);
            idle = self.wait_for_radio_off(20_000);
            reg_write(RAC_CTRL, configured_ctrl);
            if idle {
                idle = self.wait_for_radio_off(2_000);
            }
        }

        reg_write(FRC_IFC, 0xFFFF_FFFF);
        reg_write(RAC_IFC, 0xFFFF_FFFF);
        reg_write(BUFC_IFC, 0xFFFF_FFFF);
        TX_DONE.reset();
        RX_DONE.reset();
        let _ = rx_slot_change(RX_SLOT_FULL, RX_SLOT_CLOSED);
        idle && self.rac_state() == RAC_STATE_OFF
    }

    fn start_rx(&self) {
        // The IRQ-started ACK uses BUF0 while the completed frame remains in
        // BUF1. Its configured TX transition returns the radio to RX.
        if SOFTWARE_ACK_TX_PENDING.load(Ordering::Acquire) {
            return;
        }
        reg_write(BUFC_BUF1_CMD, 1);
        reg_write(BUFC_BUF2_CMD, 1);
        reg_write(FRC_IFC, 0xFFFF_FFFF);
        reg_write(RAC_IFC, 0xFFFF_FFFF);
        reg_write(SEQ_CONTROL_REG, reg_read(SEQ_CONTROL_REG) & !0x20);
        reg_write(FRC_CMD, FRC_CMD_FRAMEDETRESUME);
        reg_write(_RAC_RXENSRCEN, reg_read(_RAC_RXENSRCEN) | 0x02);
    }

    async fn wait_for_cca_rx_ready(&self) -> bool {
        let deadline = embassy_time::Instant::now() + embassy_time::Duration::from_millis(2);
        loop {
            match self.rac_state() {
                RAC_STATE_RXSEARCH | RAC_STATE_RXFRAME | RAC_STATE_RX2RX => return true,
                RAC_STATE_RXOVERFLOW..=RAC_STATE_SHUTDOWN => return false,
                _ => {}
            }
            if embassy_time::Instant::now() >= deadline {
                return false;
            }
            embassy_time::Timer::after_micros(16).await;
        }
    }

    // ── TX / RX operations ──────────────────────────────────────

    /// Transmit an IEEE 802.15.4 frame (async).
    ///
    /// The frame should contain the full MAC header + payload. The radio
    /// hardware appends the 2-byte FCS (CRC-16) automatically.
    ///
    /// TX flow (from working baremetal code):
    ///   1. Clear BUFC buffer 0 (TX)
    ///   2. Write frame bytes to BUF0_WRITEDATA (0x018)
    ///   3. Set FRC_WCNTCMP0 for fixed- or variable-length framing
    ///   4. RAC_CMD = RAC_CMD_TXEN → RAC sequencer starts TX
    ///   5. Wait for FRC_IF_TXDONE (bit 0 at FRC+0x060)
    pub async fn transmit(&mut self, frame: &[u8]) -> Result<(), RadioError> {
        if !self.initialized {
            return Err(RadioError::NotInitialized);
        }
        if frame.is_empty() || frame.len() > MAX_FRAME_LEN {
            return Err(RadioError::InvalidFrame);
        }

        // Start every TX from a known idle state. This is intentionally
        // conservative during bring-up and, crucially, clears xG1
        // RXOVERFLOW before issuing TXEN.
        if !self.force_radio_idle() {
            efr32_trace!(
                "[EFR32][tx] pre-idle recovery failed: state={}({})",
                self.rac_state(),
                rac_state_label(self.rac_state())
            );
            self.debug_snapshot("tx-pre-idle-failed");
            return Err(RadioError::HardwareError);
        }

        TX_DONE.reset();
        LAST_TX_FRC_FLAGS.store(0, Ordering::Release);
        let frame_control = if frame.len() >= 2 {
            u16::from_le_bytes([frame[0], frame[1]])
        } else {
            0
        };
        let expects_ack =
            frame.len() >= 3 && frame_control & (1 << 5) != 0 && frame_control & 0x07 != 0x02;
        EXPECTED_ACK_PENDING.store(expects_ack, Ordering::Release);
        if expects_ack {
            EXPECTED_ACK_DSN.store(frame[2], Ordering::Release);
        }

        // Debug: increment atomic TX call counter
        static TX_COUNT: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
        TX_COUNT.fetch_add(1, core::sync::atomic::Ordering::Relaxed);

        // Clear TX buffer (BUF0_CMD bit 0 = CLEAR)
        reg_write(BUFC_BUF0_CMD, 1);

        // Reinitialize the radio CRC engine before every TX frame so the FRC
        // starts from the IEEE 802.15.4 seed instead of carrying over the
        // accumulator state from a previous packet.
        reg_write(CRC_CMD, 0x0000_0001);

        // Reset protocol-timer scheduling before arming a fresh TX path.
        reg_write(PROTIMER_WRAPCNT, 0);

        // IEEE 802.15.4 PPDU format:
        //   Preamble (4 bytes) + SFD (1 byte) — handled by MODEM
        //   PHR (1 byte) = PSDU length including the 2-byte FCS
        //   PSDU = frame bytes
        //   FCS (2 bytes) — appended on-air by FRC hardware (INCLUDECRC in FCD1)
        //
        // The xG1 bare-metal flow writes PHR followed by the frame bytes.
        // IEEE 802.15.4 encodes the PSDU length including the FCS even when
        // the hardware appends that CRC on-air.
        let phr = (frame.len() + 2) as u8;
        reg_write(BUFC_BUF0_WRITEDATA, phr as u32);
        for &b in frame {
            reg_write(BUFC_BUF0_WRITEDATA, b as u32);
        }

        // In xG1 variable-length mode FCD0 handles the single-byte PHR and
        // FCD1 handles the remaining PSDU bytes. WCNTCMP0 therefore marks the
        // end of the 1-byte header, not the end of the whole packet.
        let dfl_mode = reg_read(FRC_DFLCTRL) & 0x7;
        let wcntcmp0 = if dfl_mode == 0 { frame.len() as u32 } else { 0 };
        reg_write(FRC_WCNTCMP0, wcntcmp0);

        // Clear pending FRC TX-done flags before starting
        reg_write(FRC_IFC, 0xFFFF_FFFF);

        // Reset RX_DONE before TX so that only the post-TX ACK (received during
        // the auto TX→RX transition) can trigger receive_ack().
        RX_DONE.reset();

        // Set IFPGA band select for 2.4 GHz.
        let ifpga = reg_read(RAC_IFPGACTRL);
        reg_write(RAC_IFPGACTRL, ifpga | (1 << 16)); // BANDSEL

        // Match the final xG1 RAIL start-TX operation exactly. The public xG1
        // model leaves SR0 opaque, but RAIL sets bit 7 and clears bit 3
        // immediately before TXEN. Omitting this operation left the Rust path
        // in RXOVERFLOW without ever completing FRC TX.
        reg_write(RAC_SR0_SET, 1 << 7);
        reg_write(RAC_SR0_CLEAR, 1 << 3);

        // Clear the bare-metal sequencer's "radio disabled" variable.
        let seq_ctrl = reg_read(SEQ_CONTROL_REG);
        reg_write(SEQ_CONTROL_REG, seq_ctrl & !0x20);

        self.debug_snapshot("tx-armed");

        // Start TX via RAC — the sequencer handles SYNTH cal, PA, FRC
        reg_write(RAC_CMD, RAC_CMD_TXEN);

        // Wait for TX completion (async) — NO spin loop!
        // The ACK arrives 192μs after TX end; every μs of delay here
        // pushes us closer to missing the preamble.
        let result = embassy_futures::select::select(
            TX_DONE.wait(),
            embassy_time::Timer::after(embassy_time::Duration::from_millis(10)),
        )
        .await;

        match result {
            embassy_futures::select::Either::First(ok) => {
                if ok {
                    // IMMEDIATELY enable RX for ACK reception.
                    // ACK arrives ~192μs after TX end. RX warm-up ~50-100μs.
                    // We must get here within ~90μs of TX_DONE.
                    RX_SLOT.store(RX_SLOT_FREE, Ordering::Release);
                    self.start_rx();
                    self.debug_snapshot("tx-done-rx");

                    Ok(())
                } else {
                    EXPECTED_ACK_PENDING.store(false, Ordering::Release);
                    let _tx_flags = LAST_TX_FRC_FLAGS.load(Ordering::Acquire);
                    efr32_trace!(
                        "[EFR32][tx] error: FRC_IF={:#X} RAC={}({})",
                        _tx_flags,
                        self.rac_state(),
                        rac_state_label(self.rac_state())
                    );
                    self.debug_snapshot("tx-error-stuck");
                    let recovered = self.force_radio_idle();
                    self.debug_snapshot(if recovered {
                        "tx-error-recovered"
                    } else {
                        "tx-error-recovery-failed"
                    });
                    Err(RadioError::HardwareError)
                }
            }
            embassy_futures::select::Either::Second(_) => {
                EXPECTED_ACK_PENDING.store(false, Ordering::Release);
                efr32_trace!(
                    "[EFR32][tx] timeout: FRC_IF={:#X} RAC={}({})",
                    LAST_TX_FRC_FLAGS.load(Ordering::Acquire),
                    self.rac_state(),
                    rac_state_label(self.rac_state())
                );
                self.debug_snapshot("tx-timeout-stuck");
                let recovered = self.force_radio_idle();
                self.debug_snapshot(if recovered {
                    "tx-timeout-recovered"
                } else {
                    "tx-timeout-recovery-failed"
                });
                Err(RadioError::HardwareError)
            }
        }
    }

    /// Consume a reception the FRC IRQ already completed, if any.
    pub fn take_rx_done(&self) -> bool {
        RX_DONE.try_take().is_some()
    }

    /// The frame of the last reception is left to a later
    /// [`Self::take_rx_done`].
    pub fn leave_rx_done(&self) {
        RX_DONE.signal(());
    }

    /// Let the FRC IRQ store, and acknowledge, the next frame again.
    pub fn open_rx_slot(&self) {
        // Not over a frame that is still waiting.
        let _ = rx_slot_change(RX_SLOT_CLOSED, RX_SLOT_FREE);
    }

    /// Stop the FRC IRQ from storing and acknowledging frames; `false` if
    /// one waits already.
    pub fn close_rx_slot(&self) -> bool {
        if rx_slot_change(RX_SLOT_FREE, RX_SLOT_CLOSED) == Err(RX_SLOT_FULL) {
            return false;
        }
        // The IRQ has decided on the ACK of a frame still on air: let that
        // frame in (at most 4.3 ms).
        let deadline = embassy_time::Instant::now() + embassy_time::Duration::from_millis(5);
        while SOFTWARE_ACK_PREARMED.load(Ordering::Acquire) {
            let _ = rx_slot_change(RX_SLOT_CLOSED, RX_SLOT_FREE);
            if embassy_time::Instant::now() >= deadline {
                // That frame never ended: its number is not for the next one.
                SOFTWARE_ACK_PREARMED.store(false, Ordering::Release);
                break;
            }
        }
        rx_slot_change(RX_SLOT_FREE, RX_SLOT_CLOSED) != Err(RX_SLOT_FULL)
    }

    /// Wait for the FRC IRQ to complete the next reception.
    ///
    /// Leaves the receiver and BUFC untouched: `transmit()` and
    /// [`Self::rearm_rx`] already armed RX, and the parent's indirect frame
    /// may start right after the ACK, so nothing here may restart RX in that
    /// turnaround window. Cancel-safe.
    pub async fn wait_rx_done(&self) {
        RX_DONE.wait().await;
    }

    /// Restart the receiver for a fresh reception.
    ///
    /// RXWARM through RX2RX are valid receive states. RXOVERFLOW and all
    /// TX/turnaround/error states are normalized before restarting RX.
    pub fn restart_rx(&self) -> Result<(), RadioError> {
        if !self.initialized {
            return Err(RadioError::NotInitialized);
        }
        if self.rac_state() >= RAC_STATE_RXOVERFLOW && !self.force_radio_idle() {
            self.debug_snapshot("rx-recovery-failed");
            return Err(RadioError::HardwareError);
        }

        // After TX, the sequencer returned to IDLE (RADIO_TRANSITIONS).
        // Clear flags and buffers, then re-enable RXENSRCEN.
        reg_write(BUFC_BUF1_CMD, 1); // clear RX buffer
        reg_write(BUFC_BUF2_CMD, 1); // clear length buffer
        reg_write(FRC_IFC, 0xFFFF_FFFF); // clear FRC flags
        reg_write(RAC_IFPGACTRL, 0x0000_87E6);
        self.start_rx();
        // Last: `start_rx` clears the buffers and flags.
        self.open_rx_slot();
        Ok(())
    }

    /// Re-arm RX after a completed reception without resetting `RX_DONE`.
    /// Indirect data may follow an ACK within a few milliseconds.
    pub fn rearm_rx(&self) {
        self.start_rx();
    }

    /// The frame of the last reception has been read.
    pub fn free_rx_slot(&self) {
        RX_SLOT.store(RX_SLOT_FREE, Ordering::Release);
    }

    /// Hand the MAC bytes (PHR, FCS and trailer stripped) and RSSI of the
    /// reception signalled by the last `RX_DONE` to `read`.
    ///
    /// A CRC failure, RX overflow or frame error is reported as
    /// [`RadioError::CrcError`] / [`RadioError::RxTimeout`] like the former
    /// `receive()`.
    ///
    /// The frame stays in the slot: [`Self::free_rx_slot`] releases it.
    pub fn read_rx_frame<T>(&self, read: impl FnOnce(&[u8], i8) -> T) -> Result<T, RadioError> {
        if !RX_CRC_OK.load(Ordering::Acquire) {
            return Err(RadioError::CrcError);
        }
        let len = RX_LEN.load(Ordering::Acquire) as usize;
        if len == 0 {
            return Err(RadioError::RxTimeout);
        }
        let rssi = RX_RSSI.load(Ordering::Acquire);

        // SAFETY: the FRC IRQ only writes RX_BUF while capturing the next
        // frame; this is the same single-slot hand-off the former
        // `receive()` copied from.
        let buf = unsafe { &*RX_BUF.get() };
        // BUFC holds PHR(1) + PSDU(phr) + trailer. Strip PHR and the 2-byte
        // FCS; the PHR is at most 127, so at most 125 MAC bytes remain.
        let data_len = if len > 1 {
            usize::from(buf[0] & 0x7F)
                .saturating_sub(2)
                .min(len - 1)
                .min(MAX_FRAME_LEN - 1)
        } else {
            0
        };
        Ok(read(&buf[1..1 + data_len], rssi))
    }

    /// Perform energy detection (synchronous).
    ///
    /// Reads the current RSSI from the AGC block. The receiver should
    /// already be enabled, or this returns the last measured value.
    pub fn energy_detect(&self) -> Result<(i8, bool), RadioError> {
        if !self.initialized {
            return Err(RadioError::NotInitialized);
        }

        let rssi = read_agc_rssi_dbm();
        // The generated xG1 PHY config programs AGC.CTRL1.CCATHRSH. Use
        // the AGC's thresholded result rather than comparing the raw RSSIINT
        // code against a dBm value.
        let busy = (reg_read(AGC_STATUS0) & AGC_STATUS0_CCA) == 0;

        Ok((rssi, busy))
    }

    /// RSSI (dBm) sampled by the last [`Self::clear_channel_assessment`].
    pub fn last_cca_rssi(&self) -> i8 {
        self.last_cca_rssi
    }

    pub fn software_ack_snapshot(&self) -> (u32, u32, u32, u8, u8) {
        (
            SOFTWARE_ACK_STARTED.load(Ordering::Acquire),
            SOFTWARE_ACK_COMPLETED.load(Ordering::Acquire),
            SOFTWARE_ACK_FAILED.load(Ordering::Acquire),
            SOFTWARE_ACK_LAST_DSN.load(Ordering::Acquire),
            SOFTWARE_ACK_LAST_RAC_STATE.load(Ordering::Acquire),
        )
    }

    pub fn cancel_pending_operation(&self) -> bool {
        self.force_radio_idle()
    }

    /// Perform Clear Channel Assessment (async, IEEE 802.15.4 CCA mode 1).
    ///
    /// Briefly enables the receiver to measure RF energy on the current channel.
    /// Returns `true` if the channel is busy (energy above threshold).
    pub async fn clear_channel_assessment(&mut self) -> Result<bool, RadioError> {
        if !self.initialized {
            return Err(RadioError::NotInitialized);
        }

        if !self.force_radio_idle() {
            return Err(RadioError::HardwareError);
        }
        self.start_rx();

        if !self.wait_for_cca_rx_ready().await {
            let _ = self.force_radio_idle();
            return Err(RadioError::HardwareError);
        }

        // Wait 128µs (8 symbol periods at 62.5 ksym/s) for RSSI to settle
        embassy_time::Timer::after_micros(128).await;

        let rssi = read_agc_rssi_dbm();
        let agc_status = reg_read(AGC_STATUS0);
        self.last_cca_rssi = rssi;
        let channel_clear = (agc_status & AGC_STATUS0_CCA) != 0;

        // Disable RX and clear any overflow caused during the sample.
        if !self.force_radio_idle() {
            return Err(RadioError::HardwareError);
        }

        #[cfg(feature = "efr32-trace")]
        efr32_trace!(
            "[EFR32] CCA rssi_reg={} status={:#010X} clear={}",
            rssi,
            agc_status,
            channel_clear
        );

        Ok(!channel_clear)
    }

    /// Enable continuous receive mode.
    pub fn enable_rx(&self) {
        if !self.initialized {
            return;
        }
        if self.rac_state() >= RAC_STATE_RXOVERFLOW && !self.force_radio_idle() {
            return;
        }
        // Clear RX buffer (BUF1) and length buffer (BUF2)
        reg_write(BUFC_BUF1_CMD, 1);
        reg_write(BUFC_BUF2_CMD, 1);
        reg_write(FRC_IFC, FRC_IF_RXDONE | FRC_IF_RXOF | FRC_IF_FRAMEERROR);
        reg_write(RAC_IFC, 0xFFFF_FFFF);
        // Start RX via RXENSRCEN (RAC_CMD has no RXEN bit)
        self.start_rx();
        self.open_rx_slot();
    }

    /// Disable the receiver.
    pub fn disable_rx(&self) {
        let _ = self.force_radio_idle();
    }

    /// Power down the radio to save power between TX/RX cycles.
    ///
    /// Disables radio peripheral clocks via CMU. Saves ~5–10 mA on EFR32MG1P.
    /// Call `radio_wake()` before the next TX or RX operation.
    pub fn radio_sleep(&self) {
        let _ = self.force_radio_idle();
        // Disable all radio peripheral clocks via RADIOCLKEN0
        reg_write(CMU_RADIOCLKEN0, 0);
    }

    /// Re-enable radio after `radio_sleep()`.
    pub fn radio_wake(&mut self) {
        // Re-enable all radio peripheral clocks
        reg_write(CMU_RADIOCLKEN0, 0x3FF);
        for _ in 0..1_000u32 {
            core::hint::spin_loop();
        }
        self.set_channel(self.config.channel);
    }
}

// ── IRQ handler ─────────────────────────────────────────────────

#[inline(always)]
fn software_ack_destination_matches(raw: &[u8]) -> Option<u8> {
    if !software_ack_allowed() || raw.len() < 6 {
        return None;
    }

    let frame_control = u16::from_le_bytes([raw[1], raw[2]]);
    let frame_type = frame_control & 0x07;
    let destination_mode = (frame_control >> 10) & 0x03;

    if frame_type == 0x02
        || frame_control & (1 << 5) == 0
        || frame_control & (1 << 8) != 0
        || !matches!(destination_mode, 0x02 | 0x03)
    {
        return None;
    }

    let destination_pan = u16::from_le_bytes([raw[4], raw[5]]);
    let configured_pan = SOFTWARE_ACK_PAN_ID.load(Ordering::Acquire) as u16;
    if configured_pan == 0xFFFF || (destination_pan != configured_pan && destination_pan != 0xFFFF)
    {
        return None;
    }

    match destination_mode {
        0x02 => {
            if raw.len() < 8 {
                return None;
            }
            let destination = u16::from_le_bytes([raw[6], raw[7]]);
            let configured = SOFTWARE_ACK_SHORT_ADDRESS.load(Ordering::Acquire) as u16;
            if destination == 0xFFFF || configured == 0xFFFF || destination != configured {
                return None;
            }
        }
        0x03 => {
            if raw.len() < 14 {
                return None;
            }
            if u32::from_le_bytes([raw[6], raw[7], raw[8], raw[9]])
                != SOFTWARE_ACK_EXTENDED_ADDRESS_LOW.load(Ordering::Acquire)
                || u32::from_le_bytes([raw[10], raw[11], raw[12], raw[13]])
                    != SOFTWARE_ACK_EXTENDED_ADDRESS_HIGH.load(Ordering::Acquire)
            {
                return None;
            }
        }
        _ => return None,
    }

    Some(raw[3])
}

fn rx_slot_change(from: u8, to: u8) -> Result<u8, u8> {
    RX_SLOT.compare_exchange(from, to, Ordering::AcqRel, Ordering::Acquire)
}

/// A frame is acknowledged only while [`RX_BUF`] can keep it.
#[inline(always)]
fn software_ack_allowed() -> bool {
    SOFTWARE_ACK_ENABLED.load(Ordering::Acquire) && RX_SLOT.load(Ordering::Acquire) == RX_SLOT_FREE
}

#[inline(always)]
fn early_software_ack_destination_matches(raw: &[u8]) -> Option<u8> {
    if raw.len() < 14 || !matches!(raw[1] & 0x07, 0x01 | 0x03) {
        return None;
    }
    software_ack_destination_matches(raw)
}

#[inline(always)]
fn prepare_software_ack_from_isr(sequence: u8, issue_txen: bool) {
    reg_write(BUFC_BUF0_CMD, 1);
    reg_write(CRC_CMD, 0x0000_0001);
    reg_write(PROTIMER_WRAPCNT, 0);
    reg_write(BUFC_BUF0_WRITEDATA, 5);
    reg_write(BUFC_BUF0_WRITEDATA, 0x02);
    reg_write(BUFC_BUF0_WRITEDATA, 0x00);
    reg_write(BUFC_BUF0_WRITEDATA, sequence as u32);
    reg_write(FRC_WCNTCMP0, 0);
    reg_write(FRC_IFC, FRC_IF_TXDONE | _FRC_IF_TXABORTED | _FRC_IF_TXUF);

    reg_write(RAC_IFPGACTRL, reg_read(RAC_IFPGACTRL) | (1 << 16));
    SOFTWARE_ACK_TX_PENDING.store(true, Ordering::Release);
    SOFTWARE_ACK_LAST_DSN.store(sequence, Ordering::Release);
    SOFTWARE_ACK_LAST_RAC_STATE.store(
        ((reg_read(RAC_STATUS) & RAC_STATUS_STATE_MASK) >> RAC_STATUS_STATE_SHIFT) as u8,
        Ordering::Release,
    );
    SOFTWARE_ACK_STARTED.fetch_add(1, Ordering::Relaxed);

    if issue_txen {
        reg_write(RAC_SR0_SET, 1 << 7);
        reg_write(RAC_SR0_CLEAR, 1 << 3);
        reg_write(SEQ_CONTROL_REG, reg_read(SEQ_CONTROL_REG) & !0x20);
        reg_write(SEQ_RXFRAME_TX_TIME, TX_WARM_TICKS | (TX_PRE_TICKS << 16));
        reg_write(RAC_CMD, RAC_CMD_TXEN);
    }
}

/// Drop the frame in the BUFC and search for the next one.
#[inline(always)]
fn discard_rx_frame_from_isr() {
    reg_write(BUFC_BUF1_CMD, 1);
    reg_write(BUFC_BUF2_CMD, 1);
    reg_write(SEQ_CONTROL_REG, reg_read(SEQ_CONTROL_REG) & !0x20);
    reg_write(FRC_CMD, FRC_CMD_FRAMEDETRESUME);
    reg_write(_RAC_RXENSRCEN, reg_read(_RAC_RXENSRCEN) | 0x02);
}

/// RAC/FRC interrupt handler for EFR32MG1P radio.
///
/// Reads IRQ status from both RAC and FRC, processes TX/RX completion,
/// and signals the async driver via Embassy Signal.
///
/// TX data was written to BUFC BUF0; RX data arrives in BUFC BUF1.
/// FRC_IF_TXDONE = bit 0, FRC_IF_RXDONE = bit 4.
#[unsafe(no_mangle)]
pub extern "C" fn FRC_PRI() {
    let rac_flags = reg_read(RAC_IF);
    let frc_flags = reg_read(FRC_IF);
    LAST_TX_FRC_FLAGS.store(frc_flags, Ordering::Release);

    // RAC flags are independent of the FRC header state used by auto-ACK.
    reg_write(RAC_IFC, rac_flags);
    reg_write(FRC_IFC, frc_flags);

    if frc_flags & FRC_IF_WCNTCMP2 != 0
        && !SOFTWARE_ACK_TX_PENDING.load(Ordering::Acquire)
        && !SOFTWARE_ACK_PREARMED.load(Ordering::Acquire)
        && ((reg_read(RAC_STATUS) & RAC_STATUS_STATE_MASK) >> RAC_STATUS_STATE_SHIFT)
            == RAC_STATE_RXFRAME
    {
        let sequence = unsafe {
            let raw = &(&(*BUFC_RX_RAM.get()).0)[..14];
            early_software_ack_destination_matches(raw)
        };
        if let Some(sequence) = sequence {
            SOFTWARE_ACK_PREARMED_DSN.store(sequence, Ordering::Release);
            SOFTWARE_ACK_PREARMED.store(true, Ordering::Release);
            reg_write(RAC_SR0_SET, 1 << 7);
            reg_write(RAC_SR0_CLEAR, 1 << 3);
            reg_write(SEQ_CONTROL_REG, reg_read(SEQ_CONTROL_REG) & !0x20);
            reg_write(SEQ_RXFRAME_TX_TIME, TX_WARM_TICKS | (TX_PRE_TICKS << 16));
            reg_write(RAC_CMD, RAC_CMD_TXEN);
        }
    }

    if frc_flags & (_FRC_IF_TXABORTED | _FRC_IF_TXUF) != 0 {
        SOFTWARE_ACK_PREARMED.store(false, Ordering::Release);
        if SOFTWARE_ACK_TX_PENDING.swap(false, Ordering::AcqRel) {
            SOFTWARE_ACK_FAILED.fetch_add(1, Ordering::Relaxed);
        } else {
            TX_DONE.signal(false);
        }
    }

    let auto_ack_done = frc_flags & FRC_IF_TXAFTERFRAMEDONE != 0;
    let auto_ack_tx_done =
        frc_flags & FRC_IF_TXDONE != 0 && SOFTWARE_ACK_TX_PENDING.load(Ordering::Acquire);
    if auto_ack_done || auto_ack_tx_done {
        SOFTWARE_ACK_TX_PENDING.store(false, Ordering::Release);
        SOFTWARE_ACK_COMPLETED.fetch_add(1, Ordering::Relaxed);
        reg_write(BUFC_BUF1_CMD, 1);
        reg_write(BUFC_BUF2_CMD, 1);
    } else if frc_flags & FRC_IF_TXDONE != 0 {
        TX_DONE.signal(true);
    }

    // RX completion (FRC_IF_RXDONE = bit 4)
    let frc_rx_done = frc_flags & FRC_IF_RXDONE != 0;
    let rac_rx_done = false; // RAC has no RXDONE flag

    if (frc_rx_done || rac_rx_done)
        && RX_SLOT.load(Ordering::Acquire) != RX_SLOT_FREE
        && !SOFTWARE_ACK_PREARMED.load(Ordering::Acquire)
    {
        // No room: not acknowledged, so the sender repeats it.
        discard_rx_frame_from_isr();
        return;
    }
    if frc_rx_done || rac_rx_done {
        // FRC_IF_RXDONE signals good CRC
        let crc_ok = frc_rx_done;
        RX_CRC_OK.store(crc_ok, Ordering::Release);

        if crc_ok {
            let prearmed_sequence = if SOFTWARE_ACK_PREARMED.swap(false, Ordering::AcqRel) {
                Some(SOFTWARE_ACK_PREARMED_DSN.load(Ordering::Acquire))
            } else {
                None
            };

            if let Some(sequence) = prearmed_sequence {
                prepare_software_ack_from_isr(sequence, false);
            }

            let status = reg_read(BUFC_BUF1_STATUS);
            let len = ((status & 0x1FFF) as usize).min(MAX_FRAME_LEN);
            RX_LEN.store(len as u8, Ordering::Release);

            RX_RSSI.store(read_agc_rssi_dbm(), Ordering::Release);

            unsafe {
                let buf = &mut *RX_BUF.get();
                let header_len = len.min(14);
                for byte in buf.iter_mut().take(header_len) {
                    *byte = (reg_read(BUFC_BUF1_READDATA) & 0xFF) as u8;
                }

                let frame_control = if header_len >= 3 {
                    u16::from_le_bytes([buf[1], buf[2]])
                } else {
                    0
                };
                let is_ack = frame_control & 0x07 == 0x02;
                let expected_ack = is_ack
                    && header_len >= 4
                    && EXPECTED_ACK_PENDING.load(Ordering::Acquire)
                    && buf[3] == EXPECTED_ACK_DSN.load(Ordering::Acquire);

                if is_ack && !expected_ack {
                    for _ in header_len..len {
                        let _ = reg_read(BUFC_BUF1_READDATA);
                    }
                    discard_rx_frame_from_isr();
                    return;
                }

                if expected_ack {
                    EXPECTED_ACK_PENDING.store(false, Ordering::Release);
                }

                if prearmed_sequence.is_none()
                    && let Some(sequence) = software_ack_destination_matches(&buf[..header_len])
                {
                    prepare_software_ack_from_isr(sequence, true);
                }

                for byte in buf.iter_mut().take(len).skip(header_len) {
                    *byte = (reg_read(BUFC_BUF1_READDATA) & 0xFF) as u8;
                }
            }

            RX_SLOT.store(RX_SLOT_FULL, Ordering::Release);

            if !SOFTWARE_ACK_TX_PENDING.load(Ordering::Acquire) {
                reg_write(BUFC_BUF1_CMD, 1);
                reg_write(BUFC_BUF2_CMD, 1);
            }
        } else {
            RX_LEN.store(0, Ordering::Release);
        }

        RX_DONE.signal(());
    }

    // RX overflow (FRC_IF_RXOF = bit 8) or frame error (bit 6)
    if frc_flags & (FRC_IF_RXOF | FRC_IF_FRAMEERROR) != 0 {
        SOFTWARE_ACK_PREARMED.store(false, Ordering::Release);
        if SOFTWARE_ACK_TX_PENDING.swap(false, Ordering::AcqRel) {
            SOFTWARE_ACK_FAILED.fetch_add(1, Ordering::Relaxed);
        }
        if RX_SLOT.load(Ordering::Acquire) != RX_SLOT_FULL {
            RX_CRC_OK.store(false, Ordering::Release);
            RX_LEN.store(0, Ordering::Release);
            RX_DONE.signal(());
        }
    }
}

// ── Additional IRQ Handlers ─────────────────────────────────────

/// Regular FRC interrupt handler (IRQ 3) — same logic as FRC_PRI.
#[unsafe(no_mangle)]
pub extern "C" fn FRC() {
    FRC_PRI();
}

/// RAC sequencer interrupt handler (IRQ 5).
#[unsafe(no_mangle)]
pub extern "C" fn RAC_SEQ() {
    let flags = reg_read(RAC_IF);
    reg_write(RAC_IFC, flags);
}

/// RAC state machine interrupt handler (IRQ 6).
#[unsafe(no_mangle)]
pub extern "C" fn RAC_RSM() {
    let flags = reg_read(RAC_IF);
    reg_write(RAC_IFC, flags);
}

/// BUFC interrupt handler (IRQ 7).
#[unsafe(no_mangle)]
pub extern "C" fn BUFC() {
    let flags = reg_read(BUFC_IF);
    reg_write(BUFC_IFC, flags);
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::mem::{align_of, size_of};

    /// The interrupt acknowledges a frame only while its one buffer is free,
    /// and a stored frame survives until the task takes it.
    #[test]
    fn a_frame_is_acknowledged_only_with_a_free_buffer() {
        // PHR, data frame with ACK request, short addresses.
        let frame = [
            20, 0x61, 0x88, 0x2A, 0x34, 0x12, 0x78, 0x56, 0x00, 0x00, 0, 0, 0, 0,
        ];
        SOFTWARE_ACK_PAN_ID.store(0x1234, Ordering::Release);
        SOFTWARE_ACK_SHORT_ADDRESS.store(0x5678, Ordering::Release);
        SOFTWARE_ACK_ENABLED.store(true, Ordering::Release);
        for (slot, sequence) in [
            (RX_SLOT_FREE, Some(0x2A)),
            (RX_SLOT_FULL, None),
            (RX_SLOT_CLOSED, None),
        ] {
            RX_SLOT.store(slot, Ordering::Release);
            assert_eq!(software_ack_destination_matches(&frame), sequence);
            assert_eq!(early_software_ack_destination_matches(&frame), sequence);
        }

        // The same short address in another PAN is another device.
        let mut foreign = frame;
        foreign[4] = 0x35;
        RX_SLOT.store(RX_SLOT_FREE, Ordering::Release);
        assert_eq!(software_ack_destination_matches(&foreign), None);
        assert_eq!(early_software_ack_destination_matches(&foreign), None);
        SOFTWARE_ACK_ENABLED.store(false, Ordering::Release);
    }

    #[test]
    fn bufc_backing_rings_match_hardware_geometry() {
        assert_eq!(size_of::<AlignedBuf<64>>(), 64);
        assert_eq!(size_of::<AlignedBuf<128>>(), 128);
        assert_eq!(size_of::<AlignedBuf<512>>(), 512);
        assert_eq!(align_of::<AlignedBuf<64>>(), 4);
        assert_eq!(align_of::<AlignedBuf<128>>(), 4);
        assert_eq!(align_of::<AlignedBuf<512>>(), 4);

        assert_eq!(BUFC_RX_META_RAM.get() as usize % 4, 0);
        assert_eq!(BUFC_TX_RAM.get() as usize % 4, 0);
        assert_eq!(BUFC_RX_RAM.get() as usize % 4, 0);
    }
}

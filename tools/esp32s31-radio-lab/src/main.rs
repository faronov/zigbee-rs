//! ESP32-S31 IEEE 802.15.4 radio lab (sniffer, raw transmitter, self-test).
//!
//! Bring-up gate 2 of the ESP32-S31 port: raw 802.15.4 TX/RX with a valid
//! FCS, ACK wait, hardware auto-ACK, energy detection and the TX power
//! table, on esp-hal 1.2 with the local 802.15.4 driver of zigbee-rs ported
//! to esp-radio 1.0 (vendor/esp-radio-1.0). Not a shipped image and not a
//! Zigbee stack.
//!
//! The console is the chip's USB-Serial/JTAG port and speaks the text
//! protocol of `tools/nrf52840-radio-lab` (`radio-lab-protocol`), so the
//! same host tools drive both radios; the S31 adds `ed`, `filter`, `info`
//! and `selftest` (README.md).

#![no_std]
#![no_main]

extern crate alloc;

#[macro_use]
mod console;
mod radio;
mod selftest;

use esp_backtrace as _;
use esp_hal::main;
use esp_hal::time::{Duration, Instant};
use esp_hal::usb::usb_serial_jtag::{UsbSerialJtag, UsbSerialJtagRx};
use radio_lab_protocol::{
    self as proto, Command, CommandError, Hex, LineAssembler, Push, Received, Stats, Transmitted,
    TxRequest, TxResult, TxStatus, TxSummary, Version,
};

use crate::radio::{Filter, Mode, Radio};

esp_bootloader_esp_idf::esp_app_desc!();

const FIRMWARE_VERSION: &str = env!("CARGO_PKG_VERSION");

/// Heap for esp-radio's driver (received frames are copied into its queue).
const HEAP_BYTES: usize = 24 * 1024;

const LAB_HELP: &[&str] = &[
    "ESP32-S31 extensions:",
    "  power [dBm]            query or set the TX power (range: the PHY table)",
    "  filter <pan> <short>   address filter + hardware auto-ACK (hex), receiver on",
    "  filter off             back to promiscuous receive",
    "  ed [11..26|all] [n]    energy detect: n samples of 128 us (default 16)",
    "  info                   chip, MAC, radio state, TX power table",
    "  selftest               TX power table, ED sweep, CCA+TX on 11..26, ACK-wait timeout",
];

/// Lab-only commands, checked before the shared protocol parser.
enum LabCommand {
    Power(Option<i8>),
    Filter(Option<Filter>),
    Ed { channel: Option<u8>, samples: u16 },
    Info,
    SelfTest,
}

fn parse_lab(line: &str) -> Option<Result<LabCommand, &'static str>> {
    let mut words = line.split_ascii_whitespace();
    let command = words.next()?;
    let args: [Option<&str>; 3] = [words.next(), words.next(), words.next()];
    let result = match (command, args) {
        // The shared parser only knows the nRF52840 power levels.
        ("power", [None, ..]) => Ok(LabCommand::Power(None)),
        ("power", [Some(value), None, _]) => match value.parse::<i8>() {
            Ok(dbm) if power_supported(dbm) => Ok(LabCommand::Power(Some(dbm))),
            _ => Err("power must be within the PHY's TX power table (see info)"),
        },
        ("filter", [Some("off"), None, _]) => Ok(LabCommand::Filter(None)),
        ("filter", [Some(pan), Some(short), None]) => {
            match (u16::from_str_radix(pan, 16), u16::from_str_radix(short, 16)) {
                (Ok(pan_id), Ok(short)) => Ok(LabCommand::Filter(Some(Filter {
                    pan_id,
                    short,
                    extended: lab_extended_address(),
                }))),
                _ => Err("usage: filter <pan hex> <short hex> | filter off"),
            }
        }
        ("filter", _) => Err("usage: filter <pan hex> <short hex> | filter off"),
        ("ed", [channel, samples, None]) => {
            let channel = match channel {
                None | Some("all") => Ok(None),
                Some(value) => match value.parse::<u8>() {
                    Ok(ch) if (proto::MIN_CHANNEL..=proto::MAX_CHANNEL).contains(&ch) => {
                        Ok(Some(ch))
                    }
                    _ => Err("ed channel must be 11..26 or all"),
                },
            };
            let samples = match samples {
                None => Ok(16),
                Some(value) => match value.parse::<u16>() {
                    Ok(n) if (1..=1000).contains(&n) => Ok(n),
                    _ => Err("ed samples must be 1..1000"),
                },
            };
            match (channel, samples) {
                (Ok(channel), Ok(samples)) => Ok(LabCommand::Ed { channel, samples }),
                (Err(e), _) | (_, Err(e)) => Err(e),
            }
        }
        ("ed", _) => Err("usage: ed [11..26|all] [samples]"),
        ("info", [None, ..]) => Ok(LabCommand::Info),
        ("selftest", [None, ..]) => Ok(LabCommand::SelfTest),
        _ => return None,
    };
    Some(result)
}

/// EUI-64 the lab answers to in `filter` mode: the base MAC with FF:FE in
/// the middle. A lab address only; the product's IEEE address comes from
/// eFuse as ESP-IDF's `esp_read_mac(ESP_MAC_IEEE802154)` (later PR).
fn lab_extended_address() -> u64 {
    let mac = esp_hal::efuse::base_mac_address();
    let m = mac.as_bytes();
    u64::from_be_bytes([m[0], m[1], m[2], 0xff, 0xfe, m[3], m[4], m[5]])
}

/// Whether `dbm` is within the PHY library's TX power table.
fn power_supported(dbm: i8) -> bool {
    let table = radio::tx_power_table();
    match (table.first(), table.last()) {
        (Some(&min), Some(&max)) => (min..=max).contains(&dbm),
        _ => false,
    }
}

/// Print a radio error unless the operation succeeded.
fn report(result: Result<(), esp_radio::ieee802154::Error>) {
    if let Err(error) = result {
        outln!("error: radio: {error}");
    }
}

fn now_us() -> u64 {
    Instant::now().duration_since_epoch().as_micros()
}

struct Lab {
    radio: Radio,
    stats: Stats,
    sequence: u8,
    echo: bool,
}

impl Lab {
    fn print_frames(&mut self) {
        self.radio.service();
        while self.radio.rx_pending() {
            let Some(frame) = self.radio.take_frame() else {
                break;
            };
            self.stats.rx = self.stats.rx.wrapping_add(1);
            // The radio only queues frames whose FCS checked; it overwrote
            // the FCS with RSSI/quality, so the printed FCS is recomputed.
            let mut psdu = [0u8; proto::MAX_PSDU_LEN];
            let len = frame.len + proto::FCS_LEN;
            psdu[..frame.len].copy_from_slice(frame.mpdu());
            proto::append_fcs(&mut psdu[..len]);
            outln!(
                "{}",
                Received {
                    psdu: &psdu[..len],
                    rssi_dbm: frame.rssi_dbm,
                    lqi: esp_radio::ieee802154::rssi_to_lqi(frame.rssi_dbm),
                    time_us: frame.time_us,
                }
            );
        }
    }

    fn transmit(&mut self, request: &TxRequest, input: &mut Input) {
        let psdu = request.psdu();
        if request.ack_wait && psdu[0] & 0x20 == 0 {
            outln!("error: ack needs a frame with the AR bit (FCF octet 0, 0x20)");
            return;
        }
        let mut summary = TxSummary::default();
        let mut next = Instant::now();
        for attempt in 1..=request.repeat {
            if attempt > 1 {
                next += Duration::from_millis(u64::from(request.interval_ms));
                while Instant::now() < next {
                    self.print_frames();
                    if input.line_pending() {
                        summary.aborted = true;
                        break;
                    }
                }
                if summary.aborted {
                    break;
                }
            }
            let outcome = self.radio.transmit(psdu, request.cca, request.ack_wait);
            let time_us = outcome.end_us.unwrap_or_else(now_us);
            if outcome.status.on_air() {
                self.stats.tx = self.stats.tx.wrapping_add(1);
                let mut sent = [0u8; proto::MAX_PSDU_LEN];
                let len = psdu.len() + proto::FCS_LEN;
                sent[..psdu.len()].copy_from_slice(psdu);
                proto::append_fcs(&mut sent[..len]);
                outln!(
                    "{}",
                    Transmitted {
                        psdu: &sent[..len],
                        channel: self.radio.channel(),
                        power_dbm: self.radio.power_dbm(),
                        time_us,
                    }
                );
            }
            if let (TxStatus::CcaBusy, Some(dbm)) = (outcome.status, outcome.cca_dbm) {
                outln!("cca_energy: {dbm}");
            }
            summary.record(outcome.status);
            outln!(
                "{}",
                TxResult {
                    attempt,
                    total: request.repeat,
                    status: outcome.status,
                    time_us
                }
            );
            self.print_frames();
        }
        outln!("{summary}");
    }

    fn energy_detect(&mut self, channel: Option<u8>, samples: u16) {
        let restore = self.radio.channel();
        let channels = match channel {
            Some(ch) => ch..=ch,
            None => proto::MIN_CHANNEL..=proto::MAX_CHANNEL,
        };
        for ch in channels {
            if let Err(error) = self.radio.set_channel(ch) {
                outln!("error: ed: channel: {ch}: {error}");
                continue;
            }
            let summary = selftest::EdSummary::measure(&mut self.radio, samples);
            outln!(
                "ed: channel: {} samples: {} timeouts: {} min: {} mean: {} max: {}",
                ch,
                summary.samples,
                summary.failures,
                summary.min_dbm,
                summary.mean_dbm,
                summary.max_dbm
            );
            self.print_frames();
        }
        report(self.radio.set_channel(restore));
    }

    fn info(&self) {
        let mac = esp_hal::efuse::base_mac_address();
        let revision = esp_hal::efuse::chip_revision();
        let mode = match self.radio.mode() {
            Mode::Sleep => "sleep",
            Mode::Promiscuous => "receive",
            Mode::Filter(_) => "filter",
        };
        outln!(
            "info: chip: esp32s31 revision: v{}.{} mac: {} lab_eui64: {:016x} mac_date: {:#010x} channel: {} power: {} mode: {} rx_dropped: {}",
            revision.major,
            revision.minor,
            Hex(mac.as_bytes()),
            lab_extended_address(),
            self.radio.mac_date(),
            self.radio.channel(),
            self.radio.power_dbm(),
            mode,
            self.radio.rx_dropped()
        );
        outln!("console_dropped_lines: {}", console::dropped_lines());
        outln!("txpower_table: {:?}", radio::tx_power_table());
        if let Mode::Filter(filter) = self.radio.mode() {
            outln!(
                "filter: pan: {:04x} short: {:04x} extended: {:016x}",
                filter.pan_id,
                filter.short,
                filter.extended
            );
        }
    }

    fn execute(&mut self, line: &str, input: &mut Input) {
        if let Some(command) = parse_lab(line) {
            match command {
                Err(message) => outln!("error: {message}"),
                Ok(LabCommand::Power(None)) => outln!("{}", proto::Power(self.radio.power_dbm())),
                Ok(LabCommand::Power(Some(dbm))) => report(self.radio.set_power(dbm)),
                Ok(LabCommand::Filter(filter)) => {
                    let mode = filter.map_or(Mode::Promiscuous, Mode::Filter);
                    report(self.radio.listen(mode));
                    if let Some(f) = filter {
                        outln!(
                            "filter: pan: {:04x} short: {:04x} extended: {:016x}",
                            f.pan_id,
                            f.short,
                            f.extended
                        );
                    }
                }
                Ok(LabCommand::Ed { channel, samples }) => self.energy_detect(channel, samples),
                Ok(LabCommand::Info) => self.info(),
                Ok(LabCommand::SelfTest) => selftest::run(&mut self.radio, &mut self.sequence),
            }
            return;
        }
        match proto::parse(line) {
            Ok(Command::Empty) | Ok(Command::ShellColors(_)) => {}
            Ok(Command::Sleep) => self.radio.sleep(),
            Ok(Command::Receive) => report(self.radio.listen(Mode::Promiscuous)),
            Ok(Command::ChannelGet) => outln!("{}", self.radio.channel()),
            Ok(Command::ChannelSet(channel)) => report(self.radio.set_channel(channel)),
            // Handled by `parse_lab`; the shared parser is never reached.
            Ok(Command::PowerGet) | Ok(Command::PowerSet(_)) => {}
            Ok(Command::Transmit(request)) => self.transmit(&request, input),
            Ok(Command::Version) => {
                outln!(
                    "{}",
                    Version {
                        firmware_version: FIRMWARE_VERSION
                    }
                )
            }
            Ok(Command::Help) => {
                for help in proto::HELP_LINES.iter().chain(LAB_HELP) {
                    outln!("{help}");
                }
            }
            Ok(Command::Stats) => outln!("{}", self.stats),
            Ok(Command::ShellEcho(on)) => self.echo = on,
            Err(error @ CommandError::NotFound(_))
            | Err(error @ CommandError::WrongArguments(_))
            | Err(error @ CommandError::Invalid(_)) => outln!("{error}"),
        }
    }
}

/// Console input from USB-Serial/JTAG.
struct Input {
    usb: UsbSerialJtagRx<'static, esp_hal::Blocking>,
    line: LineAssembler<{ proto::MAX_LINE_LEN }>,
    complete: bool,
}

impl Input {
    /// Feed received bytes into the line; `true` once a line is complete.
    fn poll(&mut self, echo: bool) -> bool {
        while !self.complete {
            let Ok(byte) = self.usb.read_byte() else {
                break;
            };
            match self.line.push(byte) {
                Push::Line => self.complete = true,
                Push::Overflow => {
                    outln!("error: line longer than {} octets", proto::MAX_LINE_LEN)
                }
                Push::Pending if echo => out!("{}", byte as char),
                Push::Pending => {}
            }
        }
        self.complete
    }

    /// A complete line waits (aborts a `transmit ... repeat` burst).
    fn line_pending(&mut self) -> bool {
        self.poll(false)
    }

    fn take(&mut self, out: &mut [u8; proto::MAX_LINE_LEN]) -> usize {
        let line = self.line.line();
        let len = line.len();
        out[..len].copy_from_slice(line.as_bytes());
        self.complete = false;
        len
    }
}

#[main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default());
    esp_alloc::heap_allocator!(size: HEAP_BYTES);

    let (usb_rx, usb_tx) = UsbSerialJtag::new(peripherals.USB_DEVICE).split();
    console::init(usb_tx);

    let radio = Radio::new(
        peripherals.IEEE802154,
        proto::DEFAULT_CHANNEL,
        proto::DEFAULT_TX_POWER_DBM,
    );
    let mut lab = Lab {
        radio,
        stats: Stats::default(),
        sequence: 0,
        echo: true,
    };
    let mut input = Input {
        usb: usb_rx,
        line: LineAssembler::default(),
        complete: false,
    };
    outln!(
        "{}",
        Version {
            firmware_version: FIRMWARE_VERSION
        }
    );

    let mut line = [0u8; proto::MAX_LINE_LEN];
    loop {
        lab.print_frames();
        if input.poll(lab.echo) {
            if lab.echo {
                outln!();
            }
            let len = input.take(&mut line);
            let text = core::str::from_utf8(&line[..len]).unwrap_or("");
            lab.execute(text, &mut input);
        }
    }
}

//! The lab's commands on `IdfRadioPhy` (README.md lists them and what each
//! proves).

use std::time::{Duration, Instant};

use esp_idf_radio::{IdfAesEngine, IdfRadioError, IdfRadioPhy};
use radio_lab_protocol::{
    self as proto, Command, CommandError, Hex, Received, Stats, Transmitted, TxRequest, TxResult,
    TxStatus, TxSummary, Version,
};
use zigbee_crypto::{Aes128Forward, ForwardAesProvider};
use zigbee_mac::{PhyAddressFilter, PhyError, PhyRxFrame, PlatformServices, RadioPhy};
use zigbee_types::{IeeeAddress, MacAddress, PanId, ShortAddress};

use crate::Input;
use crate::executor::Executor;

const FIRMWARE_VERSION: &str = concat!(env!("CARGO_PKG_VERSION"), "-idf");

const LAB_HELP: &[&str] = &[
    "ESP32-S31 (ESP-IDF, esp-idf-radio) extensions:",
    "  power [dBm]            query or set the TX power (range: the PHY table)",
    "  filter <pan> <short>   address filter + hardware auto-ACK (hex), receiver on",
    "  filter off             back to promiscuous receive",
    "  pending <pan> <short|eui64> on|off   Frame Pending source table (hex)",
    "  pending clear          empty the source table",
    "  ed [11..26|all] [n]    energy detect: n samples of 128 us (default 16)",
    "  info                   chip, EUI-64, radio state, esp-idf-radio counters",
    "  selftest               checks that need no second radio",
    "  aes                    AES-128 KATs and CCM* blocks on the ESP-IDF AES driver",
    "  rng [n]                RNG health test and n health-checked words (default 4)",
    "  eui64                  factory EUI-64 (esp_read_mac)",
    "Every transmission includes one CCA (esp_ieee802154_transmit with CCA).",
];

/// Addresses of the hardware frame filter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Filter {
    pub pan_id: u16,
    pub short: u16,
}

/// Receiver state the lab asked for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// `esp_ieee802154_sleep` (`sleep`, and after reset as Nordic's sniffer).
    Sleep,
    /// Every frame, no ACKs sent (`receive`).
    Promiscuous,
    /// Address filter and hardware auto-ACK (`filter <pan> <short>`).
    Filter(Filter),
}

impl Mode {
    pub const fn name(self) -> &'static str {
        match self {
            Self::Sleep => "sleep",
            Self::Promiscuous => "receive",
            Self::Filter(_) => "filter",
        }
    }
}

/// Lab-only commands, checked before the shared protocol parser.
enum LabCommand {
    Power(Option<i8>),
    Filter(Option<Filter>),
    Pending(Option<(MacAddress, bool)>),
    Ed { channel: Option<u8>, samples: u16 },
    Info,
    SelfTest,
    Aes,
    Rng(usize),
    Eui64,
    Unsupported(&'static str),
}

fn hex16(value: &str) -> Option<u16> {
    (value.len() <= 4)
        .then(|| u16::from_str_radix(value, 16).ok())
        .flatten()
}

fn parse_lab(line: &str) -> Option<Result<LabCommand, &'static str>> {
    let mut words = line.split_ascii_whitespace();
    let command = words.next()?;
    let args: [Option<&str>; 4] = [words.next(), words.next(), words.next(), words.next()];
    let result = match (command, args) {
        // The shared parser only knows the nRF52840 power levels.
        ("power", [None, ..]) => Ok(LabCommand::Power(None)),
        ("power", [Some(value), None, ..]) => value
            .parse::<i8>()
            .map(|dbm| LabCommand::Power(Some(dbm)))
            .map_err(|_| "power must be an integer dBm within the PHY's TX power table (see info)"),
        ("filter", [Some("off"), None, ..]) => Ok(LabCommand::Filter(None)),
        ("filter", [Some(pan), Some(short), None, _]) => match (hex16(pan), hex16(short)) {
            (Some(pan_id), Some(short)) => Ok(LabCommand::Filter(Some(Filter { pan_id, short }))),
            _ => Err("usage: filter <pan hex> <short hex> | filter off"),
        },
        ("filter", _) => Err("usage: filter <pan hex> <short hex> | filter off"),
        ("pending", [Some("clear"), None, ..]) => Ok(LabCommand::Pending(None)),
        ("pending", [Some(pan), Some(address), Some(state @ ("on" | "off")), None]) => {
            let pan = hex16(pan).map(PanId);
            let address = match address.len() {
                1..=4 => hex16(address).map(|short| (ShortAddress(short), None)),
                16 => u64::from_str_radix(address, 16)
                    .ok()
                    // Typed most significant octet first; IeeeAddress is
                    // over-the-air (least significant first) order.
                    .map(|eui| (ShortAddress(0), Some(eui.to_le_bytes()))),
                _ => None,
            };
            match (pan, address) {
                (Some(pan), Some((_, Some(eui)))) => Ok(LabCommand::Pending(Some((
                    MacAddress::Extended(pan, eui),
                    state == "on",
                )))),
                (Some(pan), Some((short, None))) => Ok(LabCommand::Pending(Some((
                    MacAddress::Short(pan, short),
                    state == "on",
                )))),
                _ => {
                    Err("usage: pending <pan hex> <short hex|eui64 16 hex> on|off | pending clear")
                }
            }
        }
        ("pending", _) => {
            Err("usage: pending <pan hex> <short hex|eui64 16 hex> on|off | pending clear")
        }
        ("ed", [channel, samples, None, _]) => {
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
        ("aes", [None, ..]) => Ok(LabCommand::Aes),
        ("rng", [None, ..]) => Ok(LabCommand::Rng(4)),
        ("rng", [Some(n), None, ..]) => match n.parse::<usize>() {
            Ok(n) if (1..=64).contains(&n) => Ok(LabCommand::Rng(n)),
            _ => Err("rng words must be 1..64"),
        },
        ("eui64", [None, ..]) => Ok(LabCommand::Eui64),
        // Explicitly unsupported by the ESP-IDF backend.
        ("cca", _) => Ok(LabCommand::Unsupported(
            "cca: unsupported: the ESP-IDF backend assesses the channel only as part of a \
             transmission (transmit <hex> cca)",
        )),
        ("transmit_at" | "timed", _) => Ok(LabCommand::Unsupported(
            "timed transmission: unsupported: esp-idf-radio has no transmit_at (timed-tx)",
        )),
        _ => return None,
    };
    Some(result)
}

/// The IEEE ED level (`zigbee_mac::lqi::ed_from_dbm`'s 0..=255 scale) back
/// in dBm, to 0.4 dB.
pub fn ed_level_dbm(level: u8) -> i8 {
    ((i32::from(level) * 105 + 127) / 255 - 100) as i8
}

/// `esp_chip_info_t` (ESP-IDF v6.1.1 `esp_hw_support/include/esp_chip_info.h:50-55`;
/// not in esp-idf-sys's bindings).
#[repr(C)]
#[derive(Default)]
struct ChipInfo {
    model: core::ffi::c_uint,
    features: u32,
    revision: u16,
    cores: u8,
}

unsafe extern "C" {
    /// `esp_chip_info.h:61`.
    fn esp_chip_info(out_info: *mut ChipInfo);
}

pub fn now_us() -> u64 {
    // SAFETY: plain read of the ESP-IDF system timer.
    unsafe { esp_idf_svc::sys::esp_timer_get_time() }.max(0) as u64
}

fn phy_status(result: Result<(), PhyError>) {
    if let Err(error) = result {
        outln!("error: radio: {error:?}");
    }
}

pub struct Lab {
    phy: Result<IdfRadioPhy, IdfRadioError>,
    pub exec: Executor,
    pub mode: Mode,
    /// Filter kept for sleep and for ACK-waiting transmissions outside
    /// `filter` mode (the driver receives ACKs only with the filter on).
    last_filter: Filter,
    pub channel: u8,
    pub power_dbm: i8,
    stats: Stats,
    pub sequence: u8,
    echo: bool,
    eui64: Option<IeeeAddress>,
    frame: PhyRxFrame,
}

impl Lab {
    pub fn new() -> Self {
        let phy = IdfRadioPhy::new();
        let eui64 = esp_idf_radio::factory_eui64().ok();
        let mut lab = Self {
            phy,
            exec: Executor::new(),
            mode: Mode::Sleep,
            last_filter: Filter {
                pan_id: 0xffff,
                short: 0xffff,
            },
            channel: proto::DEFAULT_CHANNEL,
            power_dbm: proto::DEFAULT_TX_POWER_DBM,
            stats: Stats::default(),
            sequence: 0,
            echo: true,
            eui64,
            frame: PhyRxFrame::EMPTY,
        };
        let (channel, power) = (lab.channel, lab.power_dbm);
        match lab.phy.as_mut() {
            Ok(phy) => {
                phy_status(phy.set_channel(channel));
                phy_status(phy.set_tx_power(power));
                phy_status(lab.apply_mode());
            }
            Err(error) => outln!("error: radio: IdfRadioPhy::new: {error:?}"),
        }
        outln!(
            "{}",
            Version {
                firmware_version: FIRMWARE_VERSION
            }
        );
        lab
    }

    pub fn echo(&self) -> bool {
        self.echo
    }

    /// The PHY, or `None` after printing why there is none.
    pub fn phy(&mut self) -> Option<&mut IdfRadioPhy> {
        match &mut self.phy {
            Ok(phy) => Some(phy),
            Err(error) => {
                outln!("error: radio: unavailable: IdfRadioPhy::new failed: {error:?}");
                None
            }
        }
    }

    fn filter_of(&self, filter: Filter) -> PhyAddressFilter {
        PhyAddressFilter {
            pan_id: PanId(filter.pan_id),
            short_address: ShortAddress(filter.short),
            extended_address: self.eui64.unwrap_or([0; 8]),
        }
    }

    /// Put the radio into [`Self::mode`].
    pub fn apply_mode(&mut self) -> Result<(), PhyError> {
        let mode = self.mode;
        let idle = self.filter_of(self.last_filter);
        let Ok(phy) = self.phy.as_mut() else {
            return Err(PhyError::Hardware);
        };
        match mode {
            Mode::Sleep => {
                // Sleep is vetoed while the receiver is needed: not
                // rx-on-when-idle, not promiscuous.
                phy.set_rx_on_when_idle(false);
                phy.set_address_filter(Some(idle))?;
                phy.sleep()
            }
            Mode::Promiscuous => {
                phy.set_rx_on_when_idle(true);
                phy.set_address_filter(None)?;
                phy.wake()
            }
            Mode::Filter(_) => {
                phy.set_rx_on_when_idle(true);
                phy.set_address_filter(Some(idle))?;
                phy.wake()
            }
        }
    }

    /// Print frames received within `timeout_us` (sleep that long when the
    /// radio is asleep or absent).
    pub fn listen(&mut self, timeout_us: u32) {
        if self.mode == Mode::Sleep || self.phy.is_err() {
            std::thread::sleep(Duration::from_micros(u64::from(timeout_us)));
            return;
        }
        let Ok(phy) = self.phy.as_mut() else { return };
        let received = self.exec.block_on(phy.receive(timeout_us, &mut self.frame));
        match received {
            Ok(true) => self.print_frame(),
            Ok(false) => {}
            Err(error) => {
                outln!("error: radio: receive: {error:?}");
                std::thread::sleep(Duration::from_micros(u64::from(timeout_us)));
            }
        }
    }

    fn print_frame(&mut self) {
        self.stats.rx = self.stats.rx.wrapping_add(1);
        let mpdu = self.frame.as_slice();
        let mut psdu = [0u8; proto::MAX_PSDU_LEN];
        let len = mpdu.len() + proto::FCS_LEN;
        psdu[..mpdu.len()].copy_from_slice(mpdu);
        // The driver only delivers frames whose FCS checked and replaces it
        // with RSSI/LQI: the printed FCS is recomputed.
        proto::append_fcs(&mut psdu[..len]);
        outln!(
            "{}",
            Received {
                psdu: &psdu[..len],
                rssi_dbm: self.frame.rssi_dbm,
                lqi: self.frame.lqi,
                time_us: now_us(),
            }
        );
        // The Frame Pending the driver configured for this Data Request's
        // auto-ACK (`esp_ieee802154_frame_info_t::pending`): its intent. The
        // driver delivers the frame the same way when it abandoned the ACK
        // (TX-ACK timeout, coexistence break, a stop), so this is not proof
        // of what went on air.
        if matches!(self.mode, Mode::Filter(_))
            && zigbee_mac::ack_pending::data_request_source(mpdu).is_some()
        {
            outln!(
                "poll: seq: {} configured_frame_pending: {}",
                mpdu[2],
                u8::from(!self.frame.acked_without_frame_pending())
            );
        }
    }

    /// One CCA + transmission, with the hardware ACK wait for `ack`.
    pub fn transmit_once(&mut self, psdu: &[u8], ack: bool) -> TxStatus {
        let Some(phy) = self.phy.as_mut().ok() else {
            return TxStatus::Error;
        };
        let result = if ack {
            match self.exec.block_on(phy.try_transmit_acknowledged(psdu)) {
                Ok(Some(ack)) => {
                    outln!("ack: frame_pending: {}", u8::from(ack.frame_pending));
                    Ok(TxStatus::Acked)
                }
                Ok(None) => Ok(TxStatus::NoAck),
                Err(error) => Err(error),
            }
        } else {
            self.exec
                .block_on(phy.try_transmit(psdu))
                .map(|()| TxStatus::Sent)
        };
        match result {
            Ok(status) => status,
            Err(PhyError::ChannelBusy) => TxStatus::CcaBusy,
            Err(error) => {
                outln!("error: radio: transmit: {error:?}");
                TxStatus::Error
            }
        }
    }

    fn transmit(&mut self, request: &TxRequest, input: &mut Input) {
        let psdu = request.psdu();
        if request.ack_wait && psdu[0] & 0x20 == 0 {
            outln!("error: ack needs a frame with the AR bit (FCF octet 0, 0x20)");
            return;
        }
        if self.phy().is_none() {
            return;
        }
        if !request.cca {
            outln!("note: transmit: cca is always on (esp_ieee802154_transmit with CCA)");
        }
        // The driver receives the Imm-Ack in hardware only with the address
        // filter on (promiscuous mode turns ACK reception off).
        let restore =
            (request.ack_wait && !matches!(self.mode, Mode::Filter(_))).then_some(self.mode);
        if restore.is_some() {
            self.mode = Mode::Filter(self.last_filter);
            phy_status(self.apply_mode());
        }
        let mut summary = TxSummary::default();
        let mut next = Instant::now();
        for attempt in 1..=request.repeat {
            if attempt > 1 {
                next += Duration::from_millis(u64::from(request.interval_ms));
                loop {
                    if input.line_pending() {
                        summary.aborted = true;
                        break;
                    }
                    let left = next.saturating_duration_since(Instant::now());
                    if left.is_zero() {
                        break;
                    }
                    self.listen(left.as_micros().min(20_000) as u32);
                }
                if summary.aborted {
                    break;
                }
            }
            let status = self.transmit_once(psdu, request.ack_wait);
            let time_us = now_us();
            if status.on_air() {
                self.stats.tx = self.stats.tx.wrapping_add(1);
                let mut sent = [0u8; proto::MAX_PSDU_LEN];
                let len = psdu.len() + proto::FCS_LEN;
                sent[..psdu.len()].copy_from_slice(psdu);
                proto::append_fcs(&mut sent[..len]);
                outln!(
                    "{}",
                    Transmitted {
                        psdu: &sent[..len],
                        channel: self.channel,
                        power_dbm: self.power_dbm,
                        time_us,
                    }
                );
            }
            summary.record(status);
            outln!(
                "{}",
                TxResult {
                    attempt,
                    total: request.repeat,
                    status,
                    time_us
                }
            );
        }
        if let Some(mode) = restore {
            self.mode = mode;
        }
        // A transmission wakes a sleeping radio: back to the asked-for mode.
        phy_status(self.apply_mode());
        outln!("{summary}");
    }

    /// `samples` ED measurements of 128 µs on the current channel, about
    /// 1 ms apart: `(dBm values, failures)`.
    pub fn ed_samples(&mut self, samples: u16) -> (Vec<i8>, u16) {
        let mut values = Vec::with_capacity(usize::from(samples));
        let mut failures = 0;
        for _ in 0..samples {
            let Some(phy) = self.phy.as_mut().ok() else {
                return (values, samples);
            };
            match self.exec.block_on(phy.energy_detect(128)) {
                Ok(level) => values.push(ed_level_dbm(level)),
                Err(_) => failures += 1,
            }
            std::thread::sleep(Duration::from_millis(1));
        }
        (values, failures)
    }

    pub fn set_channel(&mut self, channel: u8) -> Result<(), PhyError> {
        let phy = self.phy.as_mut().map_err(|_| PhyError::Hardware)?;
        phy.set_channel(channel)?;
        self.channel = channel;
        Ok(())
    }

    fn energy_detect(&mut self, channel: Option<u8>, samples: u16) {
        if self.phy().is_none() {
            return;
        }
        let restore = self.channel;
        let channels = match channel {
            Some(ch) => ch..=ch,
            None => proto::MIN_CHANNEL..=proto::MAX_CHANNEL,
        };
        for ch in channels {
            if let Err(error) = self.set_channel(ch) {
                outln!("error: ed: channel: {ch}: {error:?}");
                continue;
            }
            let (values, failures) = self.ed_samples(samples);
            let (min, mean, max) = summary(&values);
            outln!(
                "ed: channel: {} samples: {} timeouts: {} min: {} mean: {} max: {}",
                ch,
                values.len(),
                failures,
                min,
                mean,
                max
            );
        }
        phy_status(self.set_channel(restore));
        phy_status(self.apply_mode());
    }

    fn info(&mut self) {
        let mut chip = ChipInfo::default();
        // SAFETY: writes the struct.
        unsafe { esp_chip_info(&mut chip) };
        let eui = self
            .eui64
            .map(|mut eui| {
                eui.reverse();
                format!("{}", Hex(&eui))
            })
            .unwrap_or_else(|| "unknown".into());
        let range = self
            .phy
            .as_ref()
            .map(|phy| {
                let caps = phy.capabilities();
                format!("{}..{}", caps.tx_power_min, caps.tx_power_max)
            })
            .unwrap_or_else(|error| format!("{error:?}"));
        outln!(
            "info: chip: esp32s31 revision: v{}.{} cores: {} eui64: {} channel: {} power: {} mode: {} txpower_range: {}",
            chip.revision / 100,
            chip.revision % 100,
            chip.cores,
            eui,
            self.channel,
            self.power_dbm,
            self.mode.name(),
            range
        );
        let s = esp_idf_radio::radio_stats();
        outln!(
            "idf_radio: rx_frames: {} rx_ring_full: {} rx_invalid: {} handle_done_failed: {} tx_started: {} tx_done: {} tx_failed: {} tx_timeouts: {} ed_timeouts: {}",
            s.rx_frames,
            s.rx_ring_full,
            s.rx_invalid,
            s.handle_done_failed,
            s.tx_started,
            s.tx_done,
            s.tx_failed,
            s.tx_timeouts,
            s.ed_timeouts
        );
        if let Mode::Filter(filter) = self.mode {
            self.print_filter(filter);
        }
    }

    fn print_filter(&self, filter: Filter) {
        let mut eui = self.eui64.unwrap_or([0; 8]);
        eui.reverse();
        outln!(
            "filter: pan: {:04x} short: {:04x} extended: {}",
            filter.pan_id,
            filter.short,
            Hex(&eui)
        );
    }

    /// `aes`: the start-up KATs on a second engine, and CCM* blocks through
    /// the PHY's `forward_cipher` against the software AES.
    pub fn aes(&mut self) -> (u16, u16) {
        let (mut pass, mut fail) = (0u16, 0u16);
        match IdfAesEngine::new() {
            Ok(_) => {
                pass += 1;
                outln!("aes: kat: ok");
            }
            Err(error) => {
                fail += 1;
                outln!("aes: kat: fail {error:?}");
            }
        }
        let Some(phy) = self.phy.as_mut().ok() else {
            return (pass, fail + 1);
        };
        let mut mismatches = 0;
        let mut errors = 0;
        let mut key = [0u8; 16];
        let mut block = [0u8; 16];
        const BLOCKS: usize = 16;
        for _ in 0..BLOCKS {
            if phy.fill_random(&mut key).is_err() || phy.fill_random(&mut block).is_err() {
                // Without random bytes, fixed but distinct inputs.
                key[0] = key[0].wrapping_add(1);
                block[15] = block[15].wrapping_add(3);
            }
            let mut hardware = block;
            if phy
                .forward_cipher(&key)
                .encrypt_block(&mut hardware)
                .is_err()
            {
                errors += 1;
                continue;
            }
            let mut software = block;
            let Ok(()) = zigbee_crypto::SoftwareAes128::new(&key).encrypt_block(&mut software);
            if hardware != software {
                mismatches += 1;
            }
        }
        let ok = mismatches == 0 && errors == 0;
        outln!(
            "aes: blocks: {} errors: {} mismatches: {} {}",
            BLOCKS,
            errors,
            mismatches,
            if ok { "ok" } else { "fail" }
        );
        if ok {
            pass += 1;
        } else {
            fail += 1;
        }
        (pass, fail)
    }

    /// `rng`: the health test's state and `words` health-checked words.
    pub fn rng(&mut self, words: usize) -> bool {
        let Some(phy) = self.phy() else { return false };
        match phy.entropy_failure() {
            Some(failure) => {
                outln!(
                    "rng: health: failed: {} 0x{:08x}",
                    failure.test(),
                    failure.word()
                );
                return false;
            }
            None => outln!("rng: health: ok"),
        }
        let mut bytes = vec![0u8; words * 4];
        match phy.fill_random(&mut bytes) {
            Ok(()) => {
                let text: Vec<String> = bytes
                    .as_chunks::<4>()
                    .0
                    .iter()
                    .map(|w| format!("{:08x}", u32::from_le_bytes(*w)))
                    .collect();
                outln!("rng: words: {}", text.join(" "));
                true
            }
            Err(error) => {
                outln!("rng: refused: {error:?}");
                false
            }
        }
    }

    pub fn eui64(&self) -> Option<IeeeAddress> {
        let Ok(air) = esp_idf_radio::factory_eui64() else {
            outln!("eui64: error: esp_read_mac failed");
            return None;
        };
        let mut display = air;
        display.reverse();
        outln!("eui64: {} air_order: {}", Hex(&display), Hex(&air));
        Some(air)
    }

    pub fn execute(&mut self, line: &str, input: &mut Input) {
        if let Some(command) = parse_lab(line) {
            match command {
                Err(message) => outln!("error: {message}"),
                Ok(LabCommand::Power(None)) => outln!("{}", proto::Power(self.power_dbm)),
                Ok(LabCommand::Power(Some(dbm))) => {
                    if let Some(phy) = self.phy() {
                        match phy.set_tx_power(dbm) {
                            Ok(()) => self.power_dbm = dbm,
                            Err(_) => {
                                outln!(
                                    "error: power must be within the PHY's TX power table (see info)"
                                )
                            }
                        }
                    }
                }
                Ok(LabCommand::Filter(filter)) => {
                    if self.phy().is_none() {
                        return;
                    }
                    match filter {
                        Some(filter) => {
                            self.last_filter = filter;
                            self.mode = Mode::Filter(filter);
                        }
                        None => self.mode = Mode::Promiscuous,
                    }
                    phy_status(self.apply_mode());
                    if let Some(filter) = filter {
                        self.print_filter(filter);
                    }
                }
                Ok(LabCommand::Pending(request)) => {
                    let Some(phy) = self.phy() else { return };
                    match request {
                        None => {
                            phy.clear_ack_frame_pending();
                            outln!("pending: cleared");
                        }
                        Some((source, on)) => match phy.set_ack_frame_pending(&source, on) {
                            Ok(()) => {
                                outln!("pending: {source:?} {}", if on { "on" } else { "off" })
                            }
                            Err(PhyError::Hardware) => {
                                outln!("error: pending: source table full")
                            }
                            Err(error) => outln!("error: pending: {error:?}"),
                        },
                    }
                }
                Ok(LabCommand::Ed { channel, samples }) => self.energy_detect(channel, samples),
                Ok(LabCommand::Info) => self.info(),
                Ok(LabCommand::SelfTest) => crate::selftest::run(self),
                Ok(LabCommand::Aes) => {
                    let (pass, fail) = self.aes();
                    outln!("aes_done: pass: {pass} fail: {fail}");
                }
                Ok(LabCommand::Rng(words)) => {
                    self.rng(words);
                }
                Ok(LabCommand::Eui64) => {
                    self.eui64();
                }
                Ok(LabCommand::Unsupported(message)) => outln!("error: {message}"),
            }
            return;
        }
        match proto::parse(line) {
            Ok(Command::Empty) | Ok(Command::ShellColors(_)) => {}
            Ok(Command::Sleep) => {
                if self.phy().is_some() {
                    self.mode = Mode::Sleep;
                    phy_status(self.apply_mode());
                }
            }
            Ok(Command::Receive) => {
                if self.phy().is_some() {
                    self.mode = Mode::Promiscuous;
                    phy_status(self.apply_mode());
                }
            }
            Ok(Command::ChannelGet) => outln!("{}", self.channel),
            Ok(Command::ChannelSet(channel)) => phy_status(self.set_channel(channel)),
            // Handled by `parse_lab`; the shared parser is never reached.
            Ok(Command::PowerGet) | Ok(Command::PowerSet(_)) => {}
            Ok(Command::Transmit(request)) => self.transmit(&request, input),
            Ok(Command::Version) => outln!(
                "{}",
                Version {
                    firmware_version: FIRMWARE_VERSION
                }
            ),
            Ok(Command::Help) => {
                for help in proto::HELP_LINES.iter().chain(LAB_HELP) {
                    outln!("{help}");
                }
            }
            Ok(Command::Stats) => {
                let mut stats = self.stats;
                // Frames the ring dropped; the driver drops bad-FCS frames
                // without counting them (crc_error stays 0).
                stats.overflow = esp_idf_radio::radio_stats().rx_ring_full;
                outln!("{stats}");
            }
            Ok(Command::ShellEcho(on)) => self.echo = on,
            Err(error @ CommandError::NotFound(_))
            | Err(error @ CommandError::WrongArguments(_))
            | Err(error @ CommandError::Invalid(_)) => outln!("{error}"),
        }
    }
}

/// `(min, mean, max)` of `values` (zeros when empty).
pub fn summary(values: &[i8]) -> (i8, i8, i8) {
    if values.is_empty() {
        return (0, 0, 0);
    }
    let sum: i32 = values.iter().map(|&v| i32::from(v)).sum();
    (
        *values.iter().min().unwrap_or(&0),
        (sum / values.len() as i32) as i8,
        *values.iter().max().unwrap_or(&0),
    )
}

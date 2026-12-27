//! Register-level plan of the nRF52 FEM (external PA/LNA) pin control.
//!
//! The pins are switched by the RADIO's own events through PPI and GPIOTE
//! task-mode channels — never by the CPU on the radio's timeline:
//!
//! ```text
//! RADIO CCAIDLE ─PPI a─▶ GPIOTE PA on   ┬ FORK LNA off   (CCA passed; TXEN via SHORT)
//! TIMER0 CC[0]  ─PPI 20 (fixed)─▶ RADIO TXEN ┬ FORK PA on  (ISR PHY Imm-Ack, TXEN instant)
//! RADIO PHYEND  ─PPI b─▶ GPIOTE PA off                   (last TX bit on air)
//! RADIO RXREADY ─PPI c─▶ GPIOTE LNA on  ┬ FORK PA off    (receiver ramped up)
//! RADIO DISABLED─PPI d─▶ GPIOTE LNA off                  (any path to DISABLED)
//! ```
//!
//! The Embassy PHY starts its Imm-Ack from the CPU, without CCA, and switches
//! LNA off and PA on right before it (`fem::pa_on`).
//!
//! The PA is enabled when TX ramp-up *starts* (CCAIDLE → TXEN short, or
//! the TIMER0 compare that triggers TXEN for an Imm-Ack), so it settles for
//! the whole TX ramp-up — 40 µs with the ISR PHY's fast ramp-up, 130 µs with
//! Embassy's default — before the first preamble symbol. The PA is not
//! dropped on DISABLED because the RX→TX switch of a CCA transmission
//! passes through DISABLED (observed by the ISR PHY) after CCAIDLE; it is
//! dropped on PHYEND, on RXREADY, and in software by every forced-disable
//! path of both nRF PHYs, after DISABLED and before the RADIO starts again. The LNA is enabled at RXREADY (zero lead: the
//! receiver starts listening at RXREADY) and dropped at DISABLED, CCAIDLE
//! and PHY sleep.
//!
//! Everything here is pure address/value computation so the wiring is
//! host-tested; `nrf::fem` writes the plan to the hardware.

use crate::fem::{FemConfigError, FemTimingLimits};

const RADIO: u32 = 0x4000_1000;
const RADIO_TASKS_DISABLE: u32 = RADIO + 0x010;
const RADIO_SHORTS: u32 = RADIO + 0x200;
/// RADIO EVENTS_DISABLED.
pub const RADIO_EVENTS_DISABLED: u32 = RADIO + 0x110;
/// RADIO EVENTS_CCAIDLE.
pub const RADIO_EVENTS_CCAIDLE: u32 = RADIO + 0x144;
/// RADIO EVENTS_RXREADY.
pub const RADIO_EVENTS_RXREADY: u32 = RADIO + 0x158;
/// RADIO EVENTS_PHYEND.
pub const RADIO_EVENTS_PHYEND: u32 = RADIO + 0x16C;

/// `(FICR word, RADIO register)` of Nordic's configuration \[254\] of the
/// nRF52840 (\[255\] on the nRF52833), "External PAs, FEMs, and LNAs need
/// additional Radio configuration". The registers are undocumented; the
/// values are factory trims.
const FEM_TRIMS: [(u32, u32); 3] = [
    (0x1000_0330, RADIO + 0x74C),
    (0x1000_0334, RADIO + 0x584),
    (0x1000_0338, RADIO + 0x588),
];

/// RADIO writes of Nordic's configuration \[254\] / \[255\], for a RADIO behind
/// an external PA or LNA in IEEE 802.15.4 mode.
///
/// Without them a transmission may exceed the adjacent-channel limits and the
/// LNA may worsen blocking, on chips of date code 2139 and later. Those carry
/// the trims in FICR; on every other chip a word is erased and its write is
/// left out, each word on its own, as in Nordic's `nrf_802154` driver
/// (`device_config_254_apply_tx`).
///
/// A RADIO power cycle (`POWER` 0 → 1) loses them: apply them after each one,
/// before the first `RXEN` or `TXEN`.
pub fn fem_trim_writes(read_ficr: impl Fn(u32) -> u32) -> impl Iterator<Item = (u32, u32)> {
    FEM_TRIMS.into_iter().filter_map(move |(ficr, register)| {
        let trim = read_ficr(ficr);
        (trim != u32::MAX).then_some((register, trim))
    })
}

const GPIOTE: u32 = 0x4000_6000;
const GPIOTE_TASKS_SET: u32 = GPIOTE + 0x030;
const GPIOTE_TASKS_CLR: u32 = GPIOTE + 0x060;
const GPIOTE_CONFIG: u32 = GPIOTE + 0x510;
/// GPIOTE channels on nRF52833/nRF52840.
pub const GPIOTE_CHANNELS: u8 = 8;

const PPI: u32 = 0x4001_F000;
/// PPI CHENSET.
pub const PPI_CHENSET: u32 = PPI + 0x504;
/// PPI CHENCLR.
pub const PPI_CHENCLR: u32 = PPI + 0x508;
/// Programmable PPI channels (20..=31 are pre-programmed).
pub const PPI_CONFIGURABLE_CHANNELS: u8 = 20;
/// Pre-programmed channel used by the ISR PHY: `TIMER0 COMPARE[0]` → `TXEN`.
pub const PPI_CH_ACK_TXEN: u8 = 20;

const P0: u32 = 0x5000_0000;
const P1: u32 = 0x5000_0300;
const GPIO_OUTSET: u32 = 0x508;
const GPIO_OUTCLR: u32 = 0x50C;
const GPIO_PIN_CNF: u32 = 0x700;
/// PIN_CNF: DIR = output, INPUT = disconnect, no pull, S0S1, no sense.
pub const PIN_CNF_OUTPUT: u32 = 0b11;

/// GPIOTE CONFIG MODE = Task.
const GPIOTE_MODE_TASK: u32 = 3;

/// Timing the PPI scheme honours (see the module docs).
///
/// The PA lead is the TX ramp-up; 40 µs is the shorter (fast ramp-up, ISR
/// PHY) of the two nRF PHYs. The LNA has no lead: it is enabled when the
/// receiver starts listening, so a settle time above zero costs at most the
/// start of a preamble that began within it; one O-QPSK symbol (16 µs) of
/// the 8-symbol preamble is accepted.
pub const NRF_FEM_TIMING: FemTimingLimits = FemTimingLimits {
    max_pa_settle_us: 40,
    max_lna_settle_us: 16,
};

/// IEEE 802.15.4 energy units per dB on nRF52 (`ED_RSSISCALE`): energy and
/// LQI are `4 × value` where `P[dBm] = ED_RSSIOFFS + value`.
pub const NRF_ED_UNITS_PER_DB: u8 = 4;

/// nRF52833/nRF52840 RADIO TXPOWER steps (dBm), ascending. `-30` (0xE2) is
/// not one: Nordic deprecated it as an alias of -40 dBm.
pub const NRF_TX_POWER_STEPS: &[i8] = &[-40, -20, -16, -12, -8, -4, 0, 2, 3, 4, 5, 6, 7, 8];

/// One FEM control line.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FemPin {
    /// GPIO port (0 or 1).
    pub port: u8,
    /// Pin within the port (0..=31).
    pub pin: u8,
    /// `true` when the FEM function is enabled by a high level.
    pub active_high: bool,
}

impl FemPin {
    fn valid(&self) -> bool {
        self.port <= 1 && self.pin < 32
    }

    const fn port_base(&self) -> u32 {
        if self.port == 0 { P0 } else { P1 }
    }

    /// GPIO OUTSET/OUTCLR register that drives the pin to its active level.
    pub const fn active_register(&self) -> u32 {
        self.port_base()
            + if self.active_high {
                GPIO_OUTSET
            } else {
                GPIO_OUTCLR
            }
    }

    /// GPIO OUTSET/OUTCLR register that drives the pin to its inactive level.
    pub const fn inactive_register(&self) -> u32 {
        self.port_base()
            + if self.active_high {
                GPIO_OUTCLR
            } else {
                GPIO_OUTSET
            }
    }

    /// GPIO PIN_CNF register of the pin.
    pub const fn pin_cnf_register(&self) -> u32 {
        self.port_base() + GPIO_PIN_CNF + 4 * self.pin as u32
    }

    /// Bit of this pin in its port registers.
    pub const fn mask(&self) -> u32 {
        1 << self.pin
    }
}

/// GPIOTE task addresses that switch one FEM line.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LineTasks {
    pub on: u32,
    pub off: u32,
}

/// One programmed PPI channel. `fork == 0` leaves the fork unused.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PpiLink {
    pub channel: u8,
    pub eep: u32,
    pub tep: u32,
    pub fork: u32,
}

impl PpiLink {
    /// `CH[n].EEP` register.
    pub const fn eep_register(&self) -> u32 {
        PPI + 0x510 + 8 * self.channel as u32
    }

    /// `CH[n].TEP` register.
    pub const fn tep_register(&self) -> u32 {
        PPI + 0x514 + 8 * self.channel as u32
    }

    /// `FORK[n].TEP` register.
    pub const fn fork_register(&self) -> u32 {
        fork_register(self.channel)
    }
}

/// `FORK[n].TEP` register of any PPI channel (including pre-programmed ones,
/// whose fork stays programmable).
pub const fn fork_register(channel: u8) -> u32 {
    PPI + 0x910 + 4 * channel as u32
}

/// A GPIOTE CONFIG register write.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GpioteConfig {
    pub register: u32,
    pub value: u32,
}

/// Physical lines and the GPIOTE/PPI channels reserved for them.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FemLayout {
    /// CTX (PA enable) + CRX (LNA enable): AT2401C, RFX2401C, SKY66112-11
    /// in two-pin mode. Four PPI channels, two GPIOTE channels.
    TwoPin {
        pa: FemPin,
        lna: FemPin,
        gpiote_pa: u8,
        gpiote_lna: u8,
        ppi: [u8; 4],
    },
    /// PA enable only (TX-only amplifier). Three PPI channels, one GPIOTE
    /// channel.
    SinglePin {
        pa: FemPin,
        gpiote_pa: u8,
        ppi: [u8; 3],
    },
}

/// Complete, validated register plan of one FEM.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FemPlan {
    /// Pins driven to their inactive level and made outputs before GPIOTE
    /// takes them over.
    pub pins: heapless::Vec<FemPin, 3>,
    pub gpiote: heapless::Vec<GpioteConfig, 2>,
    pub links: heapless::Vec<PpiLink, 4>,
    pub pa: LineTasks,
    pub lna: Option<LineTasks>,
    /// Optional CPU-controlled power-down / chip-enable line.
    pub pdn: Option<FemPin>,
    /// CHENSET/CHENCLR mask of `links`.
    pub channel_mask: u32,
}

impl FemPlan {
    /// Task for the FORK of [`PPI_CH_ACK_TXEN`] (ISR PHY Imm-Ack): PA on at
    /// the TXEN instant.
    pub const fn ack_txen_fork(&self) -> u32 {
        self.pa.on
    }
}

/// Register writes of the fatal-path shutdown, in order: the PPI channels of
/// the plan and the Imm-Ack's TXEN off (no event raises a line again), PA
/// off, LNA off, RADIO shortcuts off, RADIO disabled. `lna_off == 0` (a
/// PA-only plan) is skipped.
pub fn shutdown_writes(
    channel_mask: u32,
    pa_off: u32,
    lna_off: u32,
) -> impl Iterator<Item = (u32, u32)> {
    [
        (PPI_CHENCLR, channel_mask | 1 << PPI_CH_ACK_TXEN),
        (pa_off, 1),
        (lna_off, 1),
        (RADIO_SHORTS, 0),
        (RADIO_TASKS_DISABLE, 1),
    ]
    .into_iter()
    .filter(|&(address, _)| address != 0)
}

const fn line_tasks(channel: u8, active_high: bool) -> LineTasks {
    let set = GPIOTE_TASKS_SET + 4 * channel as u32;
    let clr = GPIOTE_TASKS_CLR + 4 * channel as u32;
    if active_high {
        LineTasks { on: set, off: clr }
    } else {
        LineTasks { on: clr, off: set }
    }
}

/// GPIOTE CONFIG value: task mode on `pin`, OUT task polarity None (only
/// SET/CLR are used), initial output at the inactive level.
pub const fn gpiote_config_value(pin: FemPin) -> u32 {
    let out_init_high = !pin.active_high;
    GPIOTE_MODE_TASK
        | ((pin.pin as u32 & 0x1F) << 8)
        | ((pin.port as u32 & 1) << 13)
        | ((out_init_high as u32) << 20)
}

fn gpiote_config(channel: u8, pin: FemPin) -> GpioteConfig {
    GpioteConfig {
        register: GPIOTE_CONFIG + 4 * u32::from(channel),
        value: gpiote_config_value(pin),
    }
}

fn distinct(values: &[u8]) -> bool {
    values
        .iter()
        .enumerate()
        .all(|(index, value)| !values[..index].contains(value))
}

/// Validate `layout` and compute its register plan.
pub fn plan(layout: FemLayout, pdn: Option<FemPin>) -> Result<FemPlan, FemConfigError> {
    let invalid = FemConfigError::InvalidResources;
    let mut pins: heapless::Vec<FemPin, 3> = heapless::Vec::new();
    let mut gpiote = heapless::Vec::new();
    let mut links = heapless::Vec::new();
    let (pa, lna, ppi_channels): (LineTasks, Option<LineTasks>, &[u8]) = match &layout {
        FemLayout::TwoPin {
            pa,
            lna,
            gpiote_pa,
            gpiote_lna,
            ppi,
        } => {
            if !distinct(&[*gpiote_pa, *gpiote_lna])
                || *gpiote_pa >= GPIOTE_CHANNELS
                || *gpiote_lna >= GPIOTE_CHANNELS
            {
                return Err(invalid);
            }
            pins.push(*pa).map_err(|_| invalid)?;
            pins.push(*lna).map_err(|_| invalid)?;
            gpiote
                .push(gpiote_config(*gpiote_pa, *pa))
                .map_err(|_| invalid)?;
            gpiote
                .push(gpiote_config(*gpiote_lna, *lna))
                .map_err(|_| invalid)?;
            let pa_tasks = line_tasks(*gpiote_pa, pa.active_high);
            let lna_tasks = line_tasks(*gpiote_lna, lna.active_high);
            for (channel, eep, tep, fork) in [
                (ppi[0], RADIO_EVENTS_CCAIDLE, pa_tasks.on, lna_tasks.off),
                (ppi[1], RADIO_EVENTS_PHYEND, pa_tasks.off, 0),
                (ppi[2], RADIO_EVENTS_RXREADY, lna_tasks.on, pa_tasks.off),
                (ppi[3], RADIO_EVENTS_DISABLED, lna_tasks.off, 0),
            ] {
                links
                    .push(PpiLink {
                        channel,
                        eep,
                        tep,
                        fork,
                    })
                    .map_err(|_| invalid)?;
            }
            (pa_tasks, Some(lna_tasks), &ppi[..])
        }
        FemLayout::SinglePin { pa, gpiote_pa, ppi } => {
            if *gpiote_pa >= GPIOTE_CHANNELS {
                return Err(invalid);
            }
            pins.push(*pa).map_err(|_| invalid)?;
            gpiote
                .push(gpiote_config(*gpiote_pa, *pa))
                .map_err(|_| invalid)?;
            let pa_tasks = line_tasks(*gpiote_pa, pa.active_high);
            for (channel, eep, tep) in [
                (ppi[0], RADIO_EVENTS_CCAIDLE, pa_tasks.on),
                (ppi[1], RADIO_EVENTS_PHYEND, pa_tasks.off),
                (ppi[2], RADIO_EVENTS_RXREADY, pa_tasks.off),
            ] {
                links
                    .push(PpiLink {
                        channel,
                        eep,
                        tep,
                        fork: 0,
                    })
                    .map_err(|_| invalid)?;
            }
            (pa_tasks, None, &ppi[..])
        }
    };
    if !distinct(ppi_channels)
        || ppi_channels
            .iter()
            .any(|&channel| channel >= PPI_CONFIGURABLE_CHANNELS)
    {
        return Err(invalid);
    }
    if let Some(pdn) = pdn {
        pins.push(pdn).map_err(|_| invalid)?;
    }
    let psels: heapless::Vec<u8, 3> = pins.iter().map(|pin| pin.port * 32 + pin.pin).collect();
    if !pins.iter().all(FemPin::valid) || !distinct(&psels) {
        return Err(invalid);
    }
    let channel_mask = ppi_channels
        .iter()
        .fold(0u32, |mask, &channel| mask | 1 << channel);
    Ok(FemPlan {
        pins,
        gpiote,
        links,
        pa,
        lna,
        pdn,
        channel_mask,
    })
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;

    const CTX: FemPin = FemPin {
        port: 1,
        pin: 4,
        active_high: true,
    };
    const CRX: FemPin = FemPin {
        port: 1,
        pin: 2,
        active_high: true,
    };

    fn at2401c() -> FemLayout {
        FemLayout::TwoPin {
            pa: CTX,
            lna: CRX,
            gpiote_pa: 6,
            gpiote_lna: 7,
            ppi: [16, 17, 18, 19],
        }
    }

    #[test]
    fn two_pin_wiring_matches_the_timing_scheme() {
        let plan = plan(at2401c(), None).unwrap();
        // GPIOTE: TASKS_SET[6] 0x4000_6048, TASKS_CLR[6] 0x4000_6078,
        // TASKS_SET[7] 0x4000_604C, TASKS_CLR[7] 0x4000_607C.
        assert_eq!(
            plan.pa,
            LineTasks {
                on: 0x4000_6048,
                off: 0x4000_6078
            }
        );
        assert_eq!(
            plan.lna,
            Some(LineTasks {
                on: 0x4000_604C,
                off: 0x4000_607C
            })
        );
        let expected = [
            // CH16.EEP = RADIO CCAIDLE, TEP = PA on, FORK = LNA off.
            (16, 0x4000_1144, 0x4000_6048, 0x4000_607C),
            // CH17: PHYEND -> PA off.
            (17, 0x4000_116C, 0x4000_6078, 0),
            // CH18: RXREADY -> LNA on, FORK PA off.
            (18, 0x4000_1158, 0x4000_604C, 0x4000_6078),
            // CH19: DISABLED -> LNA off.
            (19, 0x4000_1110, 0x4000_607C, 0),
        ];
        assert_eq!(plan.links.len(), expected.len());
        for (link, (channel, eep, tep, fork)) in plan.links.iter().zip(expected) {
            assert_eq!(
                *link,
                PpiLink {
                    channel,
                    eep,
                    tep,
                    fork
                }
            );
        }
        let ch16 = plan.links[0];
        assert_eq!(ch16.eep_register(), 0x4001_F590);
        assert_eq!(ch16.tep_register(), 0x4001_F594);
        assert_eq!(ch16.fork_register(), 0x4001_F950);
        assert_eq!(fork_register(PPI_CH_ACK_TXEN), 0x4001_F960);
        assert_eq!(plan.ack_txen_fork(), 0x4000_6048);
        assert_eq!(plan.channel_mask, 0x000F_0000);
        // CONFIG[6] = Task | PSEL 4 | PORT 1 | OUTINIT low.
        assert_eq!(
            plan.gpiote[0],
            GpioteConfig {
                register: 0x4000_6528,
                value: 0x0000_2403
            }
        );
        assert_eq!(
            plan.gpiote[1],
            GpioteConfig {
                register: 0x4000_652C,
                value: 0x0000_2203
            }
        );
        // The PA is never dropped on DISABLED (RX->TX switch of a CCA TX).
        assert!(plan.links.iter().all(|link| {
            link.eep != RADIO_EVENTS_DISABLED
                || (link.tep != plan.pa.off && link.fork != plan.pa.off)
        }));
    }

    #[test]
    fn active_low_lines_swap_set_and_clear() {
        let pa = FemPin {
            port: 0,
            pin: 17,
            active_high: false,
        };
        let plan = plan(
            FemLayout::SinglePin {
                pa,
                gpiote_pa: 0,
                ppi: [0, 1, 2],
            },
            None,
        )
        .unwrap();
        assert_eq!(
            plan.pa,
            LineTasks {
                on: 0x4000_6060,
                off: 0x4000_6030
            }
        );
        // OUTINIT = 1 (inactive high), P0.17.
        assert_eq!(plan.gpiote[0].value, (1 << 20) | (17 << 8) | 3);
        assert_eq!(pa.active_register(), 0x5000_050C);
        assert_eq!(pa.inactive_register(), 0x5000_0508);
        assert_eq!(pa.pin_cnf_register(), 0x5000_0744);
        assert_eq!(plan.lna, None);
        let events: heapless::Vec<u32, 4> = plan.links.iter().map(|link| link.eep).collect();
        assert_eq!(
            events.as_slice(),
            [
                RADIO_EVENTS_CCAIDLE,
                RADIO_EVENTS_PHYEND,
                RADIO_EVENTS_RXREADY
            ]
        );
        assert!(plan.links.iter().all(|link| link.fork == 0));
        assert_eq!(plan.channel_mask, 0b111);
    }

    #[test]
    fn pdn_line_is_cpu_controlled() {
        let pdn = FemPin {
            port: 1,
            pin: 5,
            active_high: true,
        };
        let plan = plan(at2401c(), Some(pdn)).unwrap();
        assert_eq!(plan.pdn, Some(pdn));
        assert_eq!(plan.pins.len(), 3);
        assert_eq!(pdn.active_register(), 0x5000_0808);
        assert_eq!(pdn.inactive_register(), 0x5000_080C);
        assert_eq!(pdn.pin_cnf_register(), 0x5000_0A14);
        assert_eq!(pdn.mask(), 1 << 5);
        // The plan's links never touch the PDN line.
        assert_eq!(plan.gpiote.len(), 2);
    }

    #[test]
    fn shared_or_reserved_resources_are_rejected() {
        let reject = |layout, pdn| plan(layout, pdn).unwrap_err();
        let FemLayout::TwoPin {
            pa,
            lna,
            gpiote_pa,
            gpiote_lna,
            ppi,
        } = at2401c()
        else {
            unreachable!()
        };
        let two = |pa, lna, gpiote_pa, gpiote_lna, ppi| FemLayout::TwoPin {
            pa,
            lna,
            gpiote_pa,
            gpiote_lna,
            ppi,
        };
        let err = FemConfigError::InvalidResources;
        assert_eq!(reject(two(pa, pa, gpiote_pa, gpiote_lna, ppi), None), err);
        assert_eq!(reject(two(pa, lna, 6, 6, ppi), None), err);
        assert_eq!(reject(two(pa, lna, 8, 7, ppi), None), err);
        assert_eq!(
            reject(two(pa, lna, gpiote_pa, gpiote_lna, [16, 17, 18, 16]), None),
            err
        );
        // Pre-programmed channels (the ISR PHY's 20/26/27) are never taken.
        assert_eq!(
            reject(two(pa, lna, gpiote_pa, gpiote_lna, [16, 17, 18, 20]), None),
            err
        );
        assert_eq!(reject(at2401c(), Some(CRX)), err);
        let bad_port = FemPin {
            port: 2,
            pin: 0,
            active_high: true,
        };
        assert_eq!(reject(at2401c(), Some(bad_port)), err);
    }

    // ── The plan against the RADIO's event sequences ─────────

    /// GPIOTE outputs and the PPI channels, driven by RADIO events and by
    /// the PHYs' software writes. Times in µs.
    struct Bench {
        plan: FemPlan,
        enabled: u32,
        pa: bool,
        lna: bool,
        now: u32,
        /// (time, PA, LNA) after every change.
        trace: std::vec::Vec<(u32, bool, bool)>,
    }

    impl Bench {
        fn new() -> Self {
            let plan = plan(at2401c(), None).unwrap();
            Self {
                enabled: plan.channel_mask,
                plan,
                pa: false,
                lna: false,
                now: 0,
                trace: std::vec::Vec::new(),
            }
        }

        fn write(&mut self, address: u32, value: u32) {
            let lna = self.plan.lna.unwrap();
            match address {
                0 => {}
                PPI_CHENCLR => self.enabled &= !value,
                a if a == self.plan.pa.on => self.pa = true,
                a if a == self.plan.pa.off => self.pa = false,
                a if a == lna.on => self.lna = true,
                a if a == lna.off => self.lna = false,
                _ => {}
            }
        }

        fn settle(&mut self) {
            assert!(!(self.pa && self.lna), "PA and LNA on at {} us", self.now);
            self.trace.push((self.now, self.pa, self.lna));
        }

        /// `event`, `after` µs later: TEP and FORK of a channel fire in the
        /// same PPI cycle.
        fn event(&mut self, after: u32, event: u32) {
            self.now += after;
            let links = self.plan.links.clone();
            for link in links {
                if link.eep == event && self.enabled & (1 << link.channel) != 0 {
                    self.write(link.tep, 1);
                    self.write(link.fork, 1);
                }
            }
            self.settle();
        }

        /// TIMER0 COMPARE[0]: TXEN, and the PA through the channel's FORK.
        fn ack_txen(&mut self, after: u32) {
            self.now += after;
            self.write(self.plan.ack_txen_fork(), 1);
            self.settle();
        }

        /// A PHY's forced disable: DISABLED, then both lines in software.
        fn forced_disable(&mut self) {
            self.event(6, RADIO_EVENTS_DISABLED);
            self.write(self.plan.pa.off, 1);
            self.write(self.plan.lna.unwrap().off, 1);
            self.settle();
        }

        fn last_pa_on(&self) -> u32 {
            let mut on = None;
            let mut previous = false;
            for &(time, pa, _) in &self.trace {
                if pa && !previous {
                    on = Some(time);
                }
                previous = pa;
            }
            on.expect("the PA was never on")
        }
    }

    /// Configuration \[254\]: each FICR word decides on its own write.
    #[test]
    fn factory_trims_are_applied_only_where_ficr_has_them() {
        let writes = |ficr: [u32; 3]| -> std::vec::Vec<(u32, u32)> {
            fem_trim_writes(|address| match address {
                0x1000_0330 => ficr[0],
                0x1000_0334 => ficr[1],
                0x1000_0338 => ficr[2],
                other => panic!("read of {other:#x}"),
            })
            .collect()
        };
        assert_eq!(writes([u32::MAX; 3]), []);
        assert_eq!(
            writes([0x11, 0x22, 0x33]),
            [
                (0x4000_174C, 0x11),
                (0x4000_1584, 0x22),
                (0x4000_1588, 0x33)
            ]
        );
        assert_eq!(writes([u32::MAX, 0, u32::MAX]), [(0x4000_1584, 0)]);
    }

    /// The RADIO as the product specification draws it (RADIO, "Radio
    /// states"), stepped by a SHORTS value alone.
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    enum State {
        Disabled,
        RxIdle,
        TxRu,
        TxIdle,
        Tx,
    }

    /// Follow a CCA transmission from RXREADY through nothing but its shorts,
    /// with the front end's PPI plan attached. `stop_first`: which of the two
    /// tasks CCAIDLE triggers acts first. A STOP is given the worst it could
    /// raise, an END.
    fn cca_transmission(shorts: u32, stop_first: bool) -> Bench {
        const END_DISABLE: u32 = 1 << 1;
        const RXREADY_CCASTART: u32 = 1 << 11;
        const CCAIDLE_TXEN: u32 = 1 << 12;
        const TXREADY_START: u32 = 1 << 18;
        const PHYEND_DISABLE: u32 = 1 << 20;
        let on = |short: u32| shorts & short != 0;

        let mut bench = Bench::new();
        bench.event(RAMP_UP, RADIO_EVENTS_RXREADY);
        assert!(on(RXREADY_CCASTART));
        let mut state = State::RxIdle;
        bench.event(128, RADIO_EVENTS_CCAIDLE);
        for stop in [stop_first, !stop_first] {
            if stop && on(crate::nrf_ack::SHORT_CCAIDLE_STOP) {
                if on(END_DISABLE) {
                    state = State::Disabled;
                }
            } else if !stop && on(CCAIDLE_TXEN) && state == State::RxIdle {
                state = State::TxRu;
            }
        }
        assert_eq!(state, State::TxRu);
        // Seen on hardware: the turnaround passes through DISABLED.
        bench.event(5, RADIO_EVENTS_DISABLED);
        assert!(bench.pa && !bench.lna, "ramp-up without the PA");
        bench.now += RAMP_UP;
        state = State::TxIdle;
        if on(TXREADY_START) {
            state = State::Tx;
        }
        assert_eq!(state, State::Tx);
        assert!(bench.pa && !bench.lna, "first symbol without the PA");
        bench.event(4_000, RADIO_EVENTS_PHYEND);
        assert!(on(PHYEND_DISABLE));
        bench.event(6, RADIO_EVENTS_DISABLED);
        assert!(!bench.pa && !bench.lna);
        bench
    }

    /// The `CCAIDLE` → `STOP` short changes neither the way to TX nor a single
    /// edge of the PA or the LNA, whichever of STOP and TXEN acts first.
    #[test]
    fn the_ccaidle_stop_short_leaves_ramp_up_and_lines_alone() {
        let plain = crate::nrf_ack::cca_tx_shorts(false);
        let front_end = crate::nrf_ack::cca_tx_shorts(true);
        assert_eq!(plain, 0x0014_3800);
        assert_eq!(front_end, 0x0016_3800);
        let reference = cca_transmission(plain, true).trace;
        for stop_first in [true, false] {
            assert_eq!(cca_transmission(front_end, stop_first).trace, reference);
        }
    }

    const RAMP_UP: u32 = crate::nrf_ack::TX_RAMP_UP_US;
    /// AT2401C (SKY66112-11 binding default) PA settle time.
    const CTX_SETTLE: u32 = 23;

    #[test]
    fn cca_transmission_and_its_ack_reception() {
        let mut bench = Bench::new();
        // RXEN -> RXREADY: CCA with the LNA on.
        bench.event(RAMP_UP, RADIO_EVENTS_RXREADY);
        assert!(bench.lna && !bench.pa);
        bench.event(128, RADIO_EVENTS_CCAIDLE);
        assert!(bench.pa && !bench.lna);
        // The RX -> TX switch passes through DISABLED: the PA stays.
        bench.event(5, RADIO_EVENTS_DISABLED);
        assert!(bench.pa);
        let first_symbol = bench.last_pa_on() + RAMP_UP;
        assert!(first_symbol - bench.last_pa_on() >= CTX_SETTLE);
        bench.event(4_000, RADIO_EVENTS_PHYEND);
        assert!(!bench.pa && !bench.lna);
        let frame_end = bench.now;
        bench.event(6, RADIO_EVENTS_DISABLED);
        // The handler restarts RX: listening before the ACK's first symbol.
        bench.event(10 + RAMP_UP, RADIO_EVENTS_RXREADY);
        assert!(bench.lna && !bench.pa);
        assert!(bench.now + 5 <= frame_end + crate::nrf_ack::TURNAROUND_US);
    }

    #[test]
    fn imm_ack_turnaround() {
        let mut bench = Bench::new();
        bench.event(RAMP_UP, RADIO_EVENTS_RXREADY);
        // The frame's last bit; END lags it, the END -> DISABLE short.
        let last_bit = bench.now + 1_000;
        bench.event(1_000 + 23, RADIO_EVENTS_DISABLED);
        assert!(!bench.lna && !bench.pa);
        bench.ack_txen(crate::nrf_ack::ACK_TXEN_DELAY_US);
        assert!(bench.pa && !bench.lna);
        // On air one ramp-up after TXEN: 192 us after the last bit, with the
        // PA settled.
        let first_symbol = bench.now + RAMP_UP;
        assert_eq!(first_symbol, last_bit + crate::nrf_ack::TURNAROUND_US);
        assert!(first_symbol - bench.last_pa_on() >= CTX_SETTLE);
        bench.event(RAMP_UP + 352, RADIO_EVENTS_PHYEND);
        assert!(!bench.pa);
        bench.event(6, RADIO_EVENTS_DISABLED);
        bench.event(RAMP_UP, RADIO_EVENTS_RXREADY);
        assert!(bench.lna && !bench.pa);
    }

    #[test]
    fn busy_cca_never_raises_the_pa_and_reception_resumes() {
        let mut bench = Bench::new();
        bench.event(RAMP_UP, RADIO_EVENTS_RXREADY);
        // CCABUSY -> DISABLE short.
        bench.event(130, RADIO_EVENTS_DISABLED);
        assert!(!bench.lna && !bench.pa);
        bench.event(RAMP_UP, RADIO_EVENTS_RXREADY);
        assert!(bench.lna);
        assert!(bench.trace.iter().all(|&(_, pa, _)| !pa));
    }

    /// Energy detection (READY -> EDSTART, EDEND -> DISABLE) measures
    /// through the LNA; stopping a reception for it, or for a channel
    /// change, shuts the LNA and the restart raises it again.
    #[test]
    fn energy_detection_and_channel_changes_listen_through_the_lna() {
        let mut bench = Bench::new();
        bench.event(RAMP_UP, RADIO_EVENTS_RXREADY);
        bench.forced_disable();
        assert!(!bench.lna);
        bench.event(RAMP_UP, RADIO_EVENTS_RXREADY);
        assert!(bench.lna, "ED samples from here");
        bench.event(8 * 128, RADIO_EVENTS_DISABLED);
        assert!(!bench.lna);
        bench.event(RAMP_UP, RADIO_EVENTS_RXREADY);
        assert!(bench.lna);
        assert!(bench.trace.iter().all(|&(_, pa, _)| !pa));
    }

    /// DISABLED alone does not drop the PA (it must survive the RX -> TX
    /// switch): a transmission cut short needs the software write.
    #[test]
    fn a_cancelled_transmission_needs_the_forced_disables_software_off() {
        let mut bench = Bench::new();
        bench.event(RAMP_UP, RADIO_EVENTS_RXREADY);
        bench.event(128, RADIO_EVENTS_CCAIDLE);
        bench.event(500, RADIO_EVENTS_DISABLED);
        assert!(bench.pa, "stuck without the software write");
        bench.forced_disable();
        assert!(!bench.pa && !bench.lna);
        // The same for an Imm-Ack that never ended.
        bench.ack_txen(100);
        bench.forced_disable();
        assert!(!bench.pa && !bench.lna);
    }

    #[test]
    fn shutdown_is_final_in_every_state() {
        for prepare in [
            (|_: &mut Bench| {}) as fn(&mut Bench),
            |bench| bench.event(40, RADIO_EVENTS_RXREADY),
            |bench| bench.event(128, RADIO_EVENTS_CCAIDLE),
            |bench| bench.ack_txen(129),
        ] {
            let mut bench = Bench::new();
            prepare(&mut bench);
            let (mask, pa, lna) = (
                bench.plan.channel_mask,
                bench.plan.pa.off,
                bench.plan.lna.unwrap().off,
            );
            for (address, value) in shutdown_writes(mask, pa, lna) {
                bench.write(address, value);
            }
            assert!(!bench.pa && !bench.lna);
            // A late RADIO event moves nothing any more.
            for event in [
                RADIO_EVENTS_CCAIDLE,
                RADIO_EVENTS_RXREADY,
                RADIO_EVENTS_PHYEND,
                RADIO_EVENTS_DISABLED,
            ] {
                bench.event(1, event);
                assert!(!bench.pa && !bench.lna);
            }
        }
        // The Imm-Ack's TXEN is disarmed too; a PA-only plan has no LNA
        // write.
        let writes: std::vec::Vec<_> = shutdown_writes(0b111, 0x4000_6060, 0).collect();
        assert_eq!(writes[0], (0x4001_F508, 0b111 | 1 << 20));
        assert_eq!(writes[1], (0x4000_6060, 1));
        assert_eq!(writes[2..], [(0x4000_1200, 0), (0x4000_1010, 1)]);
    }
}

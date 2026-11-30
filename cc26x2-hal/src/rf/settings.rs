//! IEEE 802.15.4 radio settings and TX power tables.
//!
//! Transcribed from SimpleLink Low Power F2 SDK 8.33.00.16
//! (`source/ti/devices/radioconfig/.meta/config`):
//!
//! - override words: `<device>_ieee_15_4_pg*/cmd_settings/setting_ieee_802_15_4.json`
//!   (`cc2652r_ieee_15_4_pg21`, `cc2652r7_ieee_15_4_pg10`,
//!   `cc2652p_ieee_15_4_pg21`, `cc2652p7_ieee_15_4_pg10`); the coexistence
//!   and HPOSC blocks of those templates are omitted (no coex wiring, no
//!   BAW oscillator on the supported parts);
//! - ANADIV words: `driverlib/rfc.c` `RFCAnaDivTxOverride(loDivider 0,
//!   frontEndMode 0 | 255)` = `0x0532_0703` (differential) / `0x01C2_0703`
//!   (+20 dBm PA);
//! - standard PA tables: `pa_tables/cc13x2_cc26x2_r3` `LAUNCHXL-CC1352P2`
//!   (identical to `CC2652REM-7ID`) and `pa_tables/cc13x2_cc26x2_r7`
//!   `LP-CC1352P7-2` / `CC26x2-R7EM-7ID`;
//! - high-power PA tables: `LAUNCHXL-CC1352P2_20dBm` / `LP-CC1352P7-2_20dBm`
//!   (`TxHighPa`, 14..20 dBm; identical values);
//! - the +10 dBm-optimized setting of the same +20 dBm PA output on the
//!   CC2652P7/CC1352P7: `LP-CC1352P7-4_10dBm` (`TxHighPa`, 6..10 dBm) with
//!   its own TX20 override list, `cc1352p7_ieee_15_4_pg10/cmd_settings/
//!   setting_ieee_802_15_4_10_dbm.json` (IPEAK 7, PA VCTRIM 0). The same SDK
//!   files are published in TI's `simplelink-lowpower-f2-sdk` repository.
//!
//! The TI setting for every part uses the same CPE patch
//! (`rf_patch_cpe_ieee_802_15_4`) and no MCE/RFE patch.

use super::cmd::{
    END_OVERRIDE, adi_halfreg_override, hw_reg_override, tx_std_power_override, tx20_power_override,
};

/// One TX power table entry: `dbm` and the raw PA setting.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PaEntry {
    pub dbm: i8,
    pub raw: u32,
}

const fn e(dbm: i8, raw: u32) -> PaEntry {
    PaEntry { dbm, raw }
}

/// Standard PA, CC13x2/CC26x2 rev E (highest first).
pub const STD_PA_X2: [PaEntry; 15] = [
    e(5, 0x7217),
    e(4, 0x4E63),
    e(3, 0x385D),
    e(2, 0x3259),
    e(1, 0x2856),
    e(0, 0x2853),
    e(-3, 0x1893),
    e(-5, 0x12D6),
    e(-6, 0x10D4),
    e(-9, 0x0AD0),
    e(-10, 0x0ACF),
    e(-12, 0x0ACC),
    e(-15, 0x06CA),
    e(-18, 0x06C8),
    e(-20, 0x04C6),
];

/// Standard PA, CC2652P7/CC1352P7 (`LP-CC1352P7-2`).
pub const STD_PA_P7: [PaEntry; 15] = [
    e(5, 0x762E),
    e(4, 0x8220),
    e(3, 0x486F),
    e(2, 0x3E66),
    e(1, 0x3261),
    e(0, 0x2C5D),
    e(-3, 0x1899),
    e(-5, 0x1695),
    e(-6, 0x1693),
    e(-9, 0x0CD4),
    e(-10, 0x0AD3),
    e(-12, 0x0AD0),
    e(-15, 0x06CD),
    e(-18, 0x04CA),
    e(-20, 0x04C8),
];

/// Standard PA, CC2652R7 (`CC26x2-R7EM-7ID`).
pub const STD_PA_R7: [PaEntry; 15] = [
    e(5, 0x701F),
    e(4, 0x3A17),
    e(3, 0x3A64),
    e(2, 0x325F),
    e(1, 0x2C5C),
    e(0, 0x2659),
    e(-3, 0x1697),
    e(-5, 0x1693),
    e(-6, 0x1292),
    e(-9, 0x0CD3),
    e(-10, 0x0AD1),
    e(-12, 0x0ACF),
    e(-15, 0x06CD),
    e(-18, 0x06CA),
    e(-20, 0x04C8),
];

/// +20 dBm PA (P parts, 2.4 GHz path), both families.
pub const HIGH_PA: [PaEntry; 7] = [
    e(20, 0x3F_75F5),
    e(19, 0x3F_61E2),
    e(18, 0x30_47E0),
    e(17, 0x1B_4FE5),
    e(16, 0x1B_39DE),
    e(15, 0x1B_2FDA),
    e(14, 0x1B_27D6),
];

/// +20 dBm PA output in its +10 dBm setting (`LP-CC1352P7-4_10dBm`,
/// CC2652P7/CC1352P7 only), highest first. TI's table also has a 5.1 dBm
/// entry; the standard PA's +5 dBm serves that request.
pub const HIGH_PA_10DBM: [PaEntry; 5] = [
    e(10, 0x10_3F5F),
    e(9, 0x10_335A),
    e(8, 0x14_3661),
    e(7, 0x14_4F2A),
    e(6, 0x14_4F26),
];

/// Whether the compiled chip has the 10 dBm setting of the +20 dBm PA
/// (CC13x2x7/CC26x2x7 P parts). Elsewhere its tables, override list and
/// re-setup path are compiled out.
pub const PA_10DBM_SETTING: bool = cfg!(all(feature = "high-pa", not(feature = "family-x2")));

/// The +20 dBm PA settings a board's RF design supports (TI "RF design":
/// the match of the +20 dBm output and the PA tables characterized for
/// it). The board selects it; the TX power request selects the setting.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HighPaTables {
    /// Standard PA only (R parts, or a P part whose +20 dBm output is not
    /// used).
    None,
    /// The 20 dBm setting, 14..20 dBm (`LAUNCHXL-CC1352P-2`,
    /// `LP-CC1352P7-2`).
    Max20,
    /// The 10 dBm setting, 6..10 dBm (`LP-CC1352P7-4`; CC2652P7/CC1352P7).
    Max10,
    /// Both settings of a +20 dBm output matched for 2.4 GHz (the P7-2 and
    /// P7-4 LaunchPads share that match): 6..10 dBm with the 10 dBm setting,
    /// 14..20 dBm with the 20 dBm setting. CC2652P7/CC1352P7 only.
    Max10And20,
}

impl HighPaTables {
    /// The tables every existing P-part image used: the 20 dBm setting on a
    /// P part, none on an R part.
    pub const CHIP_DEFAULT: Self = if cfg!(feature = "high-pa") {
        Self::Max20
    } else {
        Self::None
    };

    /// Whether the compiled chip has these settings: any +20 dBm setting
    /// needs a P part, the 10 dBm one a CC13x2x7/CC26x2x7 (P7) part.
    pub const fn supported(self) -> bool {
        match self {
            Self::None => true,
            Self::Max20 => cfg!(feature = "high-pa"),
            Self::Max10 | Self::Max10And20 => PA_10DBM_SETTING,
        }
    }

    const fn has_20(self) -> bool {
        matches!(self, Self::Max20 | Self::Max10And20)
    }

    const fn has_10(self) -> bool {
        PA_10DBM_SETTING && matches!(self, Self::Max10 | Self::Max10And20)
    }

    /// The +20 dBm PA setting the radio is set up with before any high-PA
    /// power is selected.
    pub const fn initial_high(self) -> Pa {
        if self.has_10() && !self.has_20() {
            Pa::High10
        } else {
            Pa::High
        }
    }
}

/// Standard PA table of the compiled chip.
pub const STD_PA: &[PaEntry] = if cfg!(feature = "family-x2") {
    &STD_PA_X2
} else if cfg!(feature = "high-pa") {
    &STD_PA_P7
} else {
    &STD_PA_R7
};

/// Which amplifier (and +20 dBm PA setting) a TX power uses.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Pa {
    Standard,
    /// +20 dBm PA, 20 dBm setting ([`HIGH_PA`], [`tx20_overrides`]).
    High,
    /// +20 dBm PA, 10 dBm setting ([`HIGH_PA_10DBM`], [`tx10_overrides`]).
    High10,
}

impl Pa {
    pub const fn is_high(self) -> bool {
        !matches!(self, Self::Standard)
    }
}

/// Selected TX power.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TxPower {
    pub dbm: i8,
    pub pa: Pa,
    pub raw: u32,
}

/// Highest table setting not above `dbm` (the lowest setting when `dbm` is
/// below the table) among the board's `tables`: the 20 dBm setting from
/// 14 dBm, the 10 dBm setting for 6..13 dBm, the standard PA below. A
/// request between two tables gets the highest entry below it (12 dBm on
/// [`HighPaTables::Max10And20`] is 10 dBm), so the result never exceeds
/// the request and selecting the result again gives the same setting.
pub fn select(dbm: i8, tables: HighPaTables) -> TxPower {
    let high = |table: &[PaEntry], pa: Pa| {
        table.iter().find(|e| e.dbm <= dbm).map(|entry| TxPower {
            dbm: entry.dbm,
            pa,
            raw: entry.raw,
        })
    };
    if tables.has_20()
        && let Some(power) = high(&HIGH_PA, Pa::High)
    {
        return power;
    }
    if tables.has_10()
        && let Some(power) = high(&HIGH_PA_10DBM, Pa::High10)
    {
        return power;
    }
    let entry = STD_PA
        .iter()
        .find(|e| e.dbm <= dbm)
        .unwrap_or(&STD_PA[STD_PA.len() - 1]);
    TxPower {
        dbm: entry.dbm,
        pa: Pa::Standard,
        raw: entry.raw,
    }
}

/// Supported range in dBm.
pub const fn range(tables: HighPaTables) -> (i8, i8) {
    let max = if tables.has_20() {
        HIGH_PA[0].dbm
    } else if tables.has_10() {
        HIGH_PA_10DBM[0].dbm
    } else {
        STD_PA[0].dbm
    };
    (STD_PA[STD_PA.len() - 1].dbm, max)
}

/// Base override list length (with room for the TX20 segment jump).
pub const BASE_LEN: usize = 4;
/// TX-path override list length.
pub const TX_LEN: usize = 7;

/// `pRegOverride`: LNA bias +15 and DC/DC IPEAK 3 without dither. Index 2
/// is the end marker, which becomes the TX20 segment jump while the high
/// PA is selected (`RF_attachOverrides`).
pub const fn base_overrides() -> [u32; BASE_LEN] {
    if cfg!(feature = "high-pa") {
        [0x000F_8883, 0x00F3_88D3, END_OVERRIDE, END_OVERRIDE]
    } else {
        [0x00F3_88D3, 0x000F_8883, END_OVERRIDE, END_OVERRIDE]
    }
}

/// Index of the base list terminator that `RF_attachOverrides` replaces.
pub const BASE_END_INDEX: usize = 2;

/// `pRegOverrideTxStd` for a P part; index 0 holds the TX power.
pub const fn tx_std_overrides(raw: u16) -> [u32; TX_LEN] {
    if cfg!(feature = "family-x2") {
        [
            tx_std_power_override(raw),
            0x0532_0703,
            0x0000_8783,
            0x0502_06C3,
            hw_reg_override(0x60A8, 0x0401),
            END_OVERRIDE,
            END_OVERRIDE,
        ]
    } else {
        [
            tx_std_power_override(raw),
            0x0532_0703,
            0x00F3_88D3,
            0x0000_8783,
            0x0502_06C3,
            hw_reg_override(0x60A8, 0x0401),
            END_OVERRIDE,
        ]
    }
}

/// `pRegOverrideTx20` for a P part; index 0 holds the TX power.
pub const fn tx20_overrides(raw: u32) -> [u32; TX_LEN] {
    let rtim = if cfg!(feature = "family-x2") {
        0x0003_8783
    } else {
        0x0003_0783
    };
    [
        tx20_power_override(raw),
        0x01C2_0703,
        rtim,
        0x0102_06C3,
        hw_reg_override(0x60A8, 0x0001),
        END_OVERRIDE,
        END_OVERRIDE,
    ]
}

/// `pRegOverrideTx20` of the 10 dBm setting (P7 only); index 0 holds the
/// TX power. TI `setting_ieee_802_15_4_10_dbm.json`: IPEAK 7 without
/// dither, RTIM offset 3, high-PA synth mux, TXRX pin 0 in RX/TX, PA VCTRIM
/// 0 (two ADI 1 half-register writes).
pub const TX10_LEN: usize = 9;

pub const fn tx10_overrides(raw: u32) -> [u32; TX10_LEN] {
    [
        tx20_power_override(raw),
        0x01C2_0703,
        0x00F7_88D3,
        0x0003_0783,
        0x0102_06C3,
        hw_reg_override(0x60A8, 0x0001),
        adi_halfreg_override(true, 26, 0xF, 0x0),
        adi_halfreg_override(true, 27, 0x7, 0x0),
        END_OVERRIDE,
    ]
}

/// `txPower` escape value: take the PA setting from the TX20 overrides.
pub const TX20_ENABLED: u16 = 0xFFFF;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn selection_never_exceeds_the_request() {
        let p = select(20, HighPaTables::Max20);
        assert_eq!((p.dbm, p.pa, p.raw), (20, Pa::High, 0x3F_75F5));
        let p = select(13, HighPaTables::Max20);
        assert_eq!((p.dbm, p.pa), (5, Pa::Standard));
        let p = select(14, HighPaTables::None);
        assert_eq!((p.dbm, p.pa), (5, Pa::Standard));
        let p = select(-1, HighPaTables::None);
        assert_eq!(p.dbm, -3);
        let p = select(-40, HighPaTables::Max20);
        assert_eq!(p.dbm, -20);
        assert_eq!(range(HighPaTables::Max20), (-20, 20));
        assert_eq!(range(HighPaTables::None), (-20, 5));
        assert_eq!(range(HighPaTables::Max10And20), (-20, 20));
        let max10 = if PA_10DBM_SETTING { 10 } else { 5 };
        assert_eq!(range(HighPaTables::Max10), (-20, max10));
        assert_eq!(
            HighPaTables::Max10.supported(),
            PA_10DBM_SETTING,
            "the 10 dBm setting exists on P7 parts only"
        );
    }

    #[cfg(all(feature = "high-pa", not(feature = "family-x2")))]
    #[test]
    fn both_settings_cover_6_to_20_dbm() {
        let t = HighPaTables::Max10And20;
        let p = select(8, t);
        assert_eq!((p.dbm, p.pa, p.raw), (8, Pa::High10, 0x14_3661));
        let p = select(10, t);
        assert_eq!((p.dbm, p.pa, p.raw), (10, Pa::High10, 0x10_3F5F));
        let p = select(13, t);
        assert_eq!((p.dbm, p.pa), (10, Pa::High10));
        let p = select(14, t);
        assert_eq!((p.dbm, p.pa, p.raw), (14, Pa::High, 0x1B_27D6));
        let p = select(5, t);
        assert_eq!((p.dbm, p.pa), (5, Pa::Standard));
        let p = select(10, HighPaTables::Max10);
        assert_eq!((p.dbm, p.pa), (10, Pa::High10));
        let p = select(20, HighPaTables::Max10);
        assert_eq!((p.dbm, p.pa), (10, Pa::High10));
        // Idempotent: the selected step selects itself, never above the request.
        for tables in [
            HighPaTables::None,
            HighPaTables::Max20,
            HighPaTables::Max10,
            HighPaTables::Max10And20,
        ] {
            for dbm in i8::MIN..=i8::MAX {
                let p = select(dbm, tables);
                assert!(p.dbm <= dbm.max(range(tables).0));
                assert_eq!(select(p.dbm, tables), p);
            }
        }
        assert_eq!(HighPaTables::Max10And20.initial_high(), Pa::High);
        assert_eq!(HighPaTables::Max10.initial_high(), Pa::High10);
    }

    /// TI `setting_ieee_802_15_4_10_dbm.json` (CC1352P7 PG1.0). The two ADI
    /// words are also the ones in Koenkk's `CC1352P7_coordinator_20250321`
    /// image (built for `LP_CC1352P7_4`).
    #[test]
    fn tx10_override_list_matches_the_ti_setting() {
        let list = tx10_overrides(0x10_3F5F);
        assert_eq!(list[0], 0x002B | (0x10_3F5F << 10));
        assert_eq!(
            list[1..],
            [
                0x01C2_0703,
                0x00F7_88D3,
                0x0003_0783,
                0x0102_06C3,
                0x0001_60A8,
                0xDAF0_0002,
                0xDB07_0002,
                END_OVERRIDE,
            ]
        );
    }

    #[cfg(all(feature = "family-x2", feature = "high-pa"))]
    #[test]
    fn cc2652p_override_lists_match_the_ti_setting() {
        assert_eq!(
            base_overrides()[..3],
            [0x000F_8883, 0x00F3_88D3, END_OVERRIDE]
        );
        let std = tx_std_overrides(0x7217);
        assert_eq!(
            std[1..6],
            [
                0x0532_0703,
                0x0000_8783,
                0x0502_06C3,
                0x0401_60A8,
                END_OVERRIDE
            ]
        );
        let hi = tx20_overrides(0x3F_75F5);
        assert_eq!(hi[0], 0x002B | (0x3F_75F5 << 10));
        assert_eq!(
            hi[1..6],
            [
                0x01C2_0703,
                0x0003_8783,
                0x0102_06C3,
                0x0001_60A8,
                END_OVERRIDE
            ]
        );
        assert_eq!(STD_PA[0], e(5, 0x7217));
    }
}

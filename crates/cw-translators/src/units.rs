//! Unit tables of the translation layer.
//!
//! - [`AtfUnit`]: the ATF `UnitTypeEnum` codes (translators-and-derivatives.md §3: 8, 11,
//!   13, 14, 15, 16, 24, 28–35 and 51 are km, m, cm, mm, µm, nm, nautical miles, inches,
//!   mils, microinches, feet, yards, miles, radians, degrees and ångström). Code 0 has no
//!   entry in the table (U-TD-5) and decodes to `None`.
//! - [`InsUnits`]: the DXF `$INSUNITS` codes 1–17 with the exact centimetre factors and the
//!   flag bits of the standalone DXF translator (ui-commands-file-io.md §12).
//!
//! Internal lengths are centimetres and angles radians, as everywhere in caddywompus.

/// An ATF `UnitTypeEnum` value (§3).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum AtfUnit {
    /// Kilometre (8).
    Kilometer,
    /// Metre (11).
    Meter,
    /// Centimetre (13).
    Centimeter,
    /// Millimetre (14).
    Millimeter,
    /// Micrometre (15).
    Micrometer,
    /// Nanometre (16).
    Nanometer,
    /// Nautical mile (24).
    NauticalMile,
    /// Inch (28).
    Inch,
    /// Mil, a thousandth of an inch (29).
    Mil,
    /// Microinch (30).
    Microinch,
    /// Foot (31).
    Foot,
    /// Yard (32).
    Yard,
    /// Mile (33).
    Mile,
    /// Radian (34).
    Radian,
    /// Degree (35).
    Degree,
    /// Ångström (51).
    Angstrom,
}

impl AtfUnit {
    /// Every unit, in code order.
    pub const ALL: [AtfUnit; 16] = [
        Self::Kilometer,
        Self::Meter,
        Self::Centimeter,
        Self::Millimeter,
        Self::Micrometer,
        Self::Nanometer,
        Self::NauticalMile,
        Self::Inch,
        Self::Mil,
        Self::Microinch,
        Self::Foot,
        Self::Yard,
        Self::Mile,
        Self::Radian,
        Self::Degree,
        Self::Angstrom,
    ];

    /// The `UnitTypeEnum` code.
    #[must_use]
    pub const fn code(self) -> i32 {
        match self {
            Self::Kilometer => 8,
            Self::Meter => 11,
            Self::Centimeter => 13,
            Self::Millimeter => 14,
            Self::Micrometer => 15,
            Self::Nanometer => 16,
            Self::NauticalMile => 24,
            Self::Inch => 28,
            Self::Mil => 29,
            Self::Microinch => 30,
            Self::Foot => 31,
            Self::Yard => 32,
            Self::Mile => 33,
            Self::Radian => 34,
            Self::Degree => 35,
            Self::Angstrom => 51,
        }
    }

    /// The unit of a `UnitTypeEnum` code; `None` for codes without a table entry,
    /// including 0 (U-TD-5).
    #[must_use]
    pub fn from_code(code: i32) -> Option<Self> {
        Self::ALL.into_iter().find(|u| u.code() == code)
    }

    /// True for the length units (everything but radians and degrees).
    #[must_use]
    pub const fn is_length(self) -> bool {
        !matches!(self, Self::Radian | Self::Degree)
    }

    /// Centimetres per unit for a length unit; radians per unit for an angle unit.
    #[must_use]
    pub const fn internal_factor(self) -> f64 {
        match self {
            Self::Kilometer => 100_000.0,
            Self::Meter => 100.0,
            Self::Centimeter => 1.0,
            Self::Millimeter => 0.1,
            Self::Micrometer => 1e-4,
            Self::Nanometer => 1e-7,
            Self::NauticalMile => 185_200.0,
            Self::Inch => 2.54,
            Self::Mil => 0.00254,
            Self::Microinch => 2.54e-6,
            Self::Foot => 30.48,
            Self::Yard => 91.44,
            Self::Mile => 160_934.4,
            Self::Radian => 1.0,
            Self::Degree => std::f64::consts::PI / 180.0,
            Self::Angstrom => 1e-8,
        }
    }

    /// The factor that converts a value in `self` to `target` (both lengths or both angles).
    #[must_use]
    pub fn factor_to(self, target: AtfUnit) -> f64 {
        if self == target {
            1.0
        } else {
            self.internal_factor() / target.internal_factor()
        }
    }

    /// Metres per unit (USD `metersPerUnit`), for length units.
    #[must_use]
    pub fn meters_per_unit(self) -> f64 {
        match self {
            Self::Meter => 1.0,
            Self::Centimeter => 0.01,
            Self::Millimeter => 0.001,
            _ => self.internal_factor() / 100.0,
        }
    }
}

/// A DXF `$INSUNITS` code 1–17 (ui-commands-file-io.md §12: 1 inch, 2 foot, 3 mile, 4 mm,
/// 5 cm, 6 m, 7 km, 8 microinch, 9 mil, 10 yard, 11 ångström, 12 nm, 13 micron, 14 dm,
/// 15 dam, 16 hm, 17 Gm).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct InsUnits(u8);

/// Per code 1..=17: (flag bit, centimetres per unit). The factors are the exact double
/// constants of the standalone DXF translator (§12); 2.54e-6 is written as in the table.
const INSUNITS_TABLE: [(u64, f64); 17] = [
    (0x8, 2.54),
    (0x10, 30.48),
    (0x800, 160_934.4),
    (0x20, 0.1),
    (0x40, 1.0),
    (0x80, 100.0),
    (0x2000, 100_000.0),
    (0x4000, 2.54e-6),
    (0x100, 0.00254),
    (0x1000, 91.44),
    (0x8000, 1e-8),
    (0x10000, 1e-7),
    (0x200, 1e-4),
    (0x20000, 10.0),
    (0x40000, 1000.0),
    (0x400, 10000.0),
    (0x80000, 1e11),
];

impl InsUnits {
    /// Inches (1).
    pub const INCH: InsUnits = InsUnits(1);
    /// Millimetres (4).
    pub const MILLIMETER: InsUnits = InsUnits(4);
    /// Centimetres (5).
    pub const CENTIMETER: InsUnits = InsUnits(5);
    /// Metres (6).
    pub const METER: InsUnits = InsUnits(6);
    /// Feet (2).
    pub const FOOT: InsUnits = InsUnits(2);
    /// Microns (13).
    pub const MICRON: InsUnits = InsUnits(13);

    /// The code as a unit, when it is one of 1–17 (0, unitless, is not).
    #[must_use]
    pub fn from_code(code: i32) -> Option<Self> {
        u8::try_from(code)
            .ok()
            .filter(|c| (1..=17).contains(c))
            .map(Self)
    }

    /// The `$INSUNITS` code.
    #[must_use]
    pub const fn code(self) -> i32 {
        self.0 as i32
    }

    /// The unit's flag bit in the DXF translator's flags word.
    #[must_use]
    pub const fn flag_bit(self) -> u64 {
        INSUNITS_TABLE[self.0 as usize - 1].0
    }

    /// Centimetres per unit (the exact constant of §12).
    #[must_use]
    pub const fn cm_factor(self) -> f64 {
        INSUNITS_TABLE[self.0 as usize - 1].1
    }

    /// The factor of any `$INSUNITS` code: codes outside 1–17, including 0, give 1.0
    /// (§12, round 3).
    #[must_use]
    pub fn cm_factor_of_code(code: i32) -> f64 {
        Self::from_code(code).map_or(1.0, Self::cm_factor)
    }

    /// The `$INSUNITS` code of an ATF length unit, when DXF has one.
    #[must_use]
    pub fn from_atf(unit: AtfUnit) -> Option<Self> {
        Some(Self(match unit {
            AtfUnit::Inch => 1,
            AtfUnit::Foot => 2,
            AtfUnit::Mile => 3,
            AtfUnit::Millimeter => 4,
            AtfUnit::Centimeter => 5,
            AtfUnit::Meter => 6,
            AtfUnit::Kilometer => 7,
            AtfUnit::Microinch => 8,
            AtfUnit::Mil => 9,
            AtfUnit::Yard => 10,
            AtfUnit::Angstrom => 11,
            AtfUnit::Nanometer => 12,
            AtfUnit::Micrometer => 13,
            _ => return None,
        }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn atf_codes_round_trip_and_zero_is_unmapped() {
        for u in AtfUnit::ALL {
            assert_eq!(AtfUnit::from_code(u.code()), Some(u));
        }
        assert_eq!(AtfUnit::from_code(0), None);
        assert_eq!(AtfUnit::from_code(13), Some(AtfUnit::Centimeter));
        assert_eq!(AtfUnit::from_code(14), Some(AtfUnit::Millimeter));
        assert!(!AtfUnit::Degree.is_length());
    }

    #[test]
    fn conversion_factors() {
        assert_eq!(AtfUnit::Centimeter.factor_to(AtfUnit::Millimeter), 10.0);
        assert_eq!(AtfUnit::Meter.meters_per_unit(), 1.0);
        assert_eq!(AtfUnit::Centimeter.meters_per_unit(), 0.01);
        assert!((AtfUnit::Inch.factor_to(AtfUnit::Millimeter) - 25.4).abs() < 1e-12);
    }

    #[test]
    fn insunits_table_matches_section_12() {
        assert_eq!(InsUnits::INCH.flag_bit(), 0x8);
        assert_eq!(InsUnits::MICRON.cm_factor(), 1e-4);
        assert_eq!(InsUnits::from_code(17).unwrap().cm_factor(), 1e11);
        assert_eq!(InsUnits::from_code(8).unwrap().cm_factor(), 2.54e-6);
        assert_eq!(InsUnits::cm_factor_of_code(0), 1.0);
        assert_eq!(InsUnits::cm_factor_of_code(18), 1.0);
        assert_eq!(
            InsUnits::from_atf(AtfUnit::Millimeter),
            Some(InsUnits::MILLIMETER)
        );
        // Every flag bit is distinct.
        let mut bits: Vec<u64> = (1..=17)
            .map(|c| InsUnits::from_code(c).unwrap().flag_bit())
            .collect();
        bits.sort_unstable();
        bits.dedup();
        assert_eq!(bits.len(), 17);
    }
}

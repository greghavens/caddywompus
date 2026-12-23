//! Unit tables of the translation layer.
//!
//! - [`AtfUnit`]: the ATF `UnitTypeEnum` codes 1–55 (lengths 1–33 and 51–55, angles 34–35,
//!   masses 36–43, times 44–50). Code 0 is "no unit" and decodes to `None`.
//! - [`InsUnits`]: the DXF `$INSUNITS` codes 1–17 with the exact centimetre factors and the
//!   flag bits of the standalone DXF translator (ui-commands-file-io.md §12).
//!
//! Internal lengths are centimetres, angles radians, masses kilograms and times seconds.

/// What a unit measures.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum UnitKind {
    /// A length.
    Length,
    /// A plane angle.
    Angle,
    /// A mass.
    Mass,
    /// A time.
    Time,
}

/// An ATF `UnitTypeEnum` value (1–55).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum AtfUnit {
    /// Yottametre (1).
    Yottameter,
    /// Zettametre (2).
    Zettameter,
    /// Exametre (3).
    Exameter,
    /// Petametre (4).
    Petameter,
    /// Terametre (5).
    Terameter,
    /// Gigametre (6).
    Gigameter,
    /// Megametre (7).
    Megameter,
    /// Kilometre (8).
    Kilometer,
    /// Hectometre (9).
    Hectometer,
    /// Decametre (10).
    Decameter,
    /// Metre (11).
    Meter,
    /// Decimetre (12).
    Decimeter,
    /// Centimetre (13).
    Centimeter,
    /// Millimetre (14).
    Millimeter,
    /// Micrometre (micron) (15).
    Micrometer,
    /// Nanometre (16).
    Nanometer,
    /// Picometre (17).
    Picometer,
    /// Femtometre (18).
    Femtometer,
    /// Attometre (19).
    Attometer,
    /// Zeptometre (20).
    Zeptometer,
    /// Yoctometre (21).
    Yoctometer,
    /// Printer's point, 1/72 inch (22).
    PrinterPoint,
    /// Printer's pica, 12 points (23).
    PrinterPica,
    /// Nautical mile (24).
    NauticalMile,
    /// Astronomical unit (25).
    AstronomicalUnit,
    /// Light-year (Julian year) (26).
    LightYear,
    /// Parsec (27).
    Parsec,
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
    /// Milligram (36).
    Milligram,
    /// Gram (37).
    Gram,
    /// Kilogram (38).
    Kilogram,
    /// Tonne (39).
    Tonne,
    /// Pound (40).
    Pound,
    /// Ounce (41).
    Ounce,
    /// Slug (42).
    Slug,
    /// Ton (the US short ton, 2000 pounds) (43).
    Ton,
    /// Millisecond (44).
    Millisecond,
    /// Second (45).
    Second,
    /// Minute (46).
    Minute,
    /// Hour (47).
    Hour,
    /// Day (48).
    Day,
    /// Week (49).
    Week,
    /// Year (the Julian year of 365.25 days) (50).
    Year,
    /// Ångström (51).
    Angstrom,
    /// US survey inch, 100/3937 m (52).
    SurveyInch,
    /// US survey foot, 1200/3937 m (53).
    SurveyFoot,
    /// US survey yard, 3600/3937 m (54).
    SurveyYard,
    /// US survey mile, 6336000/3937 m (55).
    SurveyMile,
}

impl AtfUnit {
    /// Every unit, in code order.
    pub const ALL: [AtfUnit; 55] = [
        Self::Yottameter,
        Self::Zettameter,
        Self::Exameter,
        Self::Petameter,
        Self::Terameter,
        Self::Gigameter,
        Self::Megameter,
        Self::Kilometer,
        Self::Hectometer,
        Self::Decameter,
        Self::Meter,
        Self::Decimeter,
        Self::Centimeter,
        Self::Millimeter,
        Self::Micrometer,
        Self::Nanometer,
        Self::Picometer,
        Self::Femtometer,
        Self::Attometer,
        Self::Zeptometer,
        Self::Yoctometer,
        Self::PrinterPoint,
        Self::PrinterPica,
        Self::NauticalMile,
        Self::AstronomicalUnit,
        Self::LightYear,
        Self::Parsec,
        Self::Inch,
        Self::Mil,
        Self::Microinch,
        Self::Foot,
        Self::Yard,
        Self::Mile,
        Self::Radian,
        Self::Degree,
        Self::Milligram,
        Self::Gram,
        Self::Kilogram,
        Self::Tonne,
        Self::Pound,
        Self::Ounce,
        Self::Slug,
        Self::Ton,
        Self::Millisecond,
        Self::Second,
        Self::Minute,
        Self::Hour,
        Self::Day,
        Self::Week,
        Self::Year,
        Self::Angstrom,
        Self::SurveyInch,
        Self::SurveyFoot,
        Self::SurveyYard,
        Self::SurveyMile,
    ];

    /// The `UnitTypeEnum` code.
    #[must_use]
    pub const fn code(self) -> i32 {
        match self {
            Self::Yottameter => 1,
            Self::Zettameter => 2,
            Self::Exameter => 3,
            Self::Petameter => 4,
            Self::Terameter => 5,
            Self::Gigameter => 6,
            Self::Megameter => 7,
            Self::Kilometer => 8,
            Self::Hectometer => 9,
            Self::Decameter => 10,
            Self::Meter => 11,
            Self::Decimeter => 12,
            Self::Centimeter => 13,
            Self::Millimeter => 14,
            Self::Micrometer => 15,
            Self::Nanometer => 16,
            Self::Picometer => 17,
            Self::Femtometer => 18,
            Self::Attometer => 19,
            Self::Zeptometer => 20,
            Self::Yoctometer => 21,
            Self::PrinterPoint => 22,
            Self::PrinterPica => 23,
            Self::NauticalMile => 24,
            Self::AstronomicalUnit => 25,
            Self::LightYear => 26,
            Self::Parsec => 27,
            Self::Inch => 28,
            Self::Mil => 29,
            Self::Microinch => 30,
            Self::Foot => 31,
            Self::Yard => 32,
            Self::Mile => 33,
            Self::Radian => 34,
            Self::Degree => 35,
            Self::Milligram => 36,
            Self::Gram => 37,
            Self::Kilogram => 38,
            Self::Tonne => 39,
            Self::Pound => 40,
            Self::Ounce => 41,
            Self::Slug => 42,
            Self::Ton => 43,
            Self::Millisecond => 44,
            Self::Second => 45,
            Self::Minute => 46,
            Self::Hour => 47,
            Self::Day => 48,
            Self::Week => 49,
            Self::Year => 50,
            Self::Angstrom => 51,
            Self::SurveyInch => 52,
            Self::SurveyFoot => 53,
            Self::SurveyYard => 54,
            Self::SurveyMile => 55,
        }
    }

    /// The unit of a `UnitTypeEnum` code; `None` for 0 (no unit) and codes past the table.
    #[must_use]
    pub fn from_code(code: i32) -> Option<Self> {
        usize::try_from(code)
            .ok()
            .filter(|c| (1..=55).contains(c))
            .map(|c| Self::ALL[c - 1])
    }

    /// What the unit measures.
    #[must_use]
    pub const fn kind(self) -> UnitKind {
        match self.code() {
            34 | 35 => UnitKind::Angle,
            36..=43 => UnitKind::Mass,
            44..=50 => UnitKind::Time,
            _ => UnitKind::Length,
        }
    }

    /// True for the length units.
    #[must_use]
    pub const fn is_length(self) -> bool {
        matches!(self.kind(), UnitKind::Length)
    }

    /// The internal value of one unit: centimetres for a length, radians for an angle,
    /// kilograms for a mass, seconds for a time.
    #[must_use]
    pub const fn internal_factor(self) -> f64 {
        match self {
            Self::Yottameter => 1e+26,
            Self::Zettameter => 1e+23,
            Self::Exameter => 1e+20,
            Self::Petameter => 1e+17,
            Self::Terameter => 100000000000000.0,
            Self::Gigameter => 100000000000.0,
            Self::Megameter => 100000000.0,
            Self::Kilometer => 100000.0,
            Self::Hectometer => 10000.0,
            Self::Decameter => 1000.0,
            Self::Meter => 100.0,
            Self::Decimeter => 10.0,
            Self::Centimeter => 1.0,
            Self::Millimeter => 0.1,
            Self::Micrometer => 0.0001,
            Self::Nanometer => 1e-07,
            Self::Picometer => 1e-10,
            Self::Femtometer => 1e-13,
            Self::Attometer => 1e-16,
            Self::Zeptometer => 1e-19,
            Self::Yoctometer => 1e-22,
            Self::PrinterPoint => 2.54 / 72.0,
            Self::PrinterPica => 2.54 / 6.0,
            Self::NauticalMile => 185200.0,
            Self::AstronomicalUnit => 14959787070000.0,
            Self::LightYear => 9.4607304725808e+17,
            Self::Parsec => 3.0856775814913674e+18,
            Self::Inch => 2.54,
            Self::Mil => 0.00254,
            Self::Microinch => 2.54e-06,
            Self::Foot => 30.48,
            Self::Yard => 91.44,
            Self::Mile => 160934.4,
            Self::Radian => 1.0,
            Self::Degree => std::f64::consts::PI / 180.0,
            Self::Milligram => 1e-06,
            Self::Gram => 0.001,
            Self::Kilogram => 1.0,
            Self::Tonne => 1000.0,
            Self::Pound => 0.45359237,
            Self::Ounce => 0.028349523125,
            Self::Slug => 14.593902937206364,
            Self::Ton => 907.18474,
            Self::Millisecond => 0.001,
            Self::Second => 1.0,
            Self::Minute => 60.0,
            Self::Hour => 3600.0,
            Self::Day => 86400.0,
            Self::Week => 604800.0,
            Self::Year => 31557600.0,
            Self::Angstrom => 1e-08,
            Self::SurveyInch => 10_000.0 / 3937.0,
            Self::SurveyFoot => 120_000.0 / 3937.0,
            Self::SurveyYard => 360_000.0 / 3937.0,
            Self::SurveyMile => 633_600_000.0 / 3937.0,
        }
    }

    /// The factor that converts a value in `self` to `target` (of the same kind).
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
            AtfUnit::Decimeter => 14,
            AtfUnit::Decameter => 15,
            AtfUnit::Hectometer => 16,
            AtfUnit::Gigameter => 17,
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
        assert_eq!(AtfUnit::from_code(56), None);
        assert_eq!(AtfUnit::from_code(1), Some(AtfUnit::Yottameter));
        assert_eq!(AtfUnit::from_code(55), Some(AtfUnit::SurveyMile));
        assert_eq!(AtfUnit::Pound.kind(), UnitKind::Mass);
        assert_eq!(AtfUnit::Week.kind(), UnitKind::Time);
        assert_eq!(AtfUnit::Degree.kind(), UnitKind::Angle);
        assert!(AtfUnit::SurveyFoot.is_length());
        assert!((AtfUnit::SurveyFoot.factor_to(AtfUnit::Foot) - 1.000_002).abs() < 1e-9);
        assert!((AtfUnit::PrinterPica.factor_to(AtfUnit::PrinterPoint) - 12.0).abs() < 1e-12);
        // Every InsUnits code maps back to an ATF unit with the same factor.
        for u in AtfUnit::ALL {
            if let Some(i) = InsUnits::from_atf(u) {
                assert!((i.cm_factor() - u.internal_factor()).abs() <= 1e-12 * u.internal_factor());
            }
        }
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

//! Unit systems, API unit enumerations and the unit context used to resolve context-dependent
//! unit names.

use crate::complex::ComplexUnit;
use crate::dims::Dimensions;
use crate::error::UnitError;
use crate::prefix::Prefix;
use crate::simple::SimpleUnit;

/// The design unit systems, with their API values.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum UnitSystem {
    /// Any combination of display units.
    Custom = 0,
    /// Millimetre and gram.
    MillimeterGram = 1,
    /// Centimetre and gram.
    CentimeterGram = 2,
    /// Metre and kilogram.
    MeterKilogram = 3,
    /// Inch and ounce (mass).
    InchOunce = 4,
    /// Foot and pound (mass).
    FootPound = 5,
}

impl UnitSystem {
    /// All systems in API order.
    pub const ALL: [UnitSystem; 6] = [
        UnitSystem::Custom,
        UnitSystem::MillimeterGram,
        UnitSystem::CentimeterGram,
        UnitSystem::MeterKilogram,
        UnitSystem::InchOunce,
        UnitSystem::FootPound,
    ];

    /// The system for an API value; `None` outside 0..=5.
    #[must_use]
    pub fn from_api(v: i32) -> Option<Self> {
        Some(match v {
            0 => Self::Custom,
            1 => Self::MillimeterGram,
            2 => Self::CentimeterGram,
            3 => Self::MeterKilogram,
            4 => Self::InchOunce,
            5 => Self::FootPound,
            _ => return None,
        })
    }

    /// The API value.
    #[inline]
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }

    /// The persisted system id string.
    #[must_use]
    pub const fn id(self) -> &'static str {
        match self {
            Self::Custom => "Custom",
            Self::MillimeterGram => "MmMKS",
            Self::CentimeterGram => "CmMKS",
            Self::MeterKilogram => "MMKS",
            Self::InchOunce => "InchImperial",
            Self::FootPound => "Imperial",
        }
    }

    /// The system for a persisted id string (exact match).
    #[must_use]
    pub fn from_id(id: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|s| s.id() == id)
    }

    /// The system's length unit (`None` for [`UnitSystem::Custom`]).
    #[must_use]
    pub fn length_unit(self) -> Option<ComplexUnit> {
        Some(match self {
            Self::Custom => return None,
            Self::MillimeterGram => ComplexUnit::prefixed(SimpleUnit::Meter, Some(Prefix::Milli)),
            Self::CentimeterGram => ComplexUnit::prefixed(SimpleUnit::Meter, Some(Prefix::Centi)),
            Self::MeterKilogram => ComplexUnit::simple(SimpleUnit::Meter),
            Self::InchOunce => ComplexUnit::simple(SimpleUnit::Inch),
            Self::FootPound => ComplexUnit::simple(SimpleUnit::Foot),
        })
    }

    /// The system's mass unit (`None` for [`UnitSystem::Custom`]).
    #[must_use]
    pub fn mass_unit(self) -> Option<ComplexUnit> {
        Some(match self {
            Self::Custom => return None,
            Self::MillimeterGram | Self::CentimeterGram => ComplexUnit::simple(SimpleUnit::Gram),
            Self::MeterKilogram => ComplexUnit::prefixed(SimpleUnit::Gram, Some(Prefix::Kilo)),
            Self::InchOunce => ComplexUnit::simple(SimpleUnit::OunceMass),
            Self::FootPound => ComplexUnit::simple(SimpleUnit::PoundMass),
        })
    }

    /// Whether the system is imperial (temperatures in Fahrenheit).
    #[must_use]
    pub const fn is_imperial(self) -> bool {
        matches!(self, Self::InchOunce | Self::FootPound)
    }
}

/// API distance units.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum DistanceUnits {
    /// Millimeter.
    Millimeter = 0,
    /// Centimeter.
    Centimeter = 1,
    /// Meter.
    Meter = 2,
    /// Inch.
    Inch = 3,
    /// Foot.
    Foot = 4,
    /// Yard.
    Yard = 5,
    /// Micron.
    Micron = 6,
    /// Hectometer.
    Hectometer = 7,
    /// Mile.
    Mile = 8,
    /// Mil.
    Mil = 9,
    /// Nautical mile.
    NauticalMile = 10,
}

impl DistanceUnits {
    /// The value for an API integer; `None` outside 0..=10.
    #[must_use]
    pub fn from_api(v: i32) -> Option<Self> {
        Some(match v {
            0 => Self::Millimeter,
            1 => Self::Centimeter,
            2 => Self::Meter,
            3 => Self::Inch,
            4 => Self::Foot,
            5 => Self::Yard,
            6 => Self::Micron,
            7 => Self::Hectometer,
            8 => Self::Mile,
            9 => Self::Mil,
            10 => Self::NauticalMile,
            _ => return None,
        })
    }

    /// The unit.
    #[must_use]
    pub fn unit(self) -> ComplexUnit {
        match self {
            Self::Millimeter => ComplexUnit::prefixed(SimpleUnit::Meter, Some(Prefix::Milli)),
            Self::Centimeter => ComplexUnit::prefixed(SimpleUnit::Meter, Some(Prefix::Centi)),
            Self::Meter => ComplexUnit::simple(SimpleUnit::Meter),
            Self::Inch => ComplexUnit::simple(SimpleUnit::Inch),
            Self::Foot => ComplexUnit::simple(SimpleUnit::Foot),
            Self::Yard => ComplexUnit::simple(SimpleUnit::Yard),
            Self::Micron => ComplexUnit::simple(SimpleUnit::Micron),
            Self::Hectometer => ComplexUnit::prefixed(SimpleUnit::Meter, Some(Prefix::Hecto)),
            Self::Mile => ComplexUnit::simple(SimpleUnit::Mile),
            Self::Mil => ComplexUnit::simple(SimpleUnit::Mil),
            Self::NauticalMile => ComplexUnit::simple(SimpleUnit::NauticalMile),
        }
    }
}

/// API mass units.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum MassUnits {
    /// Gram.
    Gram = 0,
    /// Kilogram.
    Kilogram = 1,
    /// Pound.
    Pound = 2,
    /// Ounce.
    Ounce = 3,
    /// Ton.
    Ton = 4,
    /// Slug.
    Slug = 5,
}

impl MassUnits {
    /// The value for an API integer; `None` outside 0..=5.
    #[must_use]
    pub fn from_api(v: i32) -> Option<Self> {
        Some(match v {
            0 => Self::Gram,
            1 => Self::Kilogram,
            2 => Self::Pound,
            3 => Self::Ounce,
            4 => Self::Ton,
            5 => Self::Slug,
            _ => return None,
        })
    }

    /// The unit.
    #[must_use]
    pub fn unit(self) -> ComplexUnit {
        match self {
            Self::Gram => ComplexUnit::simple(SimpleUnit::Gram),
            Self::Kilogram => ComplexUnit::prefixed(SimpleUnit::Gram, Some(Prefix::Kilo)),
            Self::Pound => ComplexUnit::simple(SimpleUnit::PoundMass),
            Self::Ounce => ComplexUnit::simple(SimpleUnit::OunceMass),
            Self::Ton => ComplexUnit::simple(SimpleUnit::TonMass),
            Self::Slug => ComplexUnit::simple(SimpleUnit::Slug),
        }
    }
}

/// Simulation force units, with their API values.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum ForceUnits {
    /// The document's active force unit (read-only alias).
    Default = 0,
    /// Unknown (maps to no unit).
    Unknown = 1,
    /// Newton.
    Newton = 2,
    /// Dyne.
    Dyne = 3,
    /// Pound-force.
    Pound = 4,
    /// Ounce-force.
    Ounce = 5,
    /// Ton-force.
    Ton = 6,
}

impl ForceUnits {
    /// The value for an API integer; `None` outside 0..=6.
    #[must_use]
    pub fn from_api(v: i32) -> Option<Self> {
        Some(match v {
            0 => Self::Default,
            1 => Self::Unknown,
            2 => Self::Newton,
            3 => Self::Dyne,
            4 => Self::Pound,
            5 => Self::Ounce,
            6 => Self::Ton,
            _ => return None,
        })
    }

    /// The concrete unit (`None` for `Default` and `Unknown`).
    #[must_use]
    pub const fn unit(self) -> Option<SimpleUnit> {
        match self {
            Self::Newton => Some(SimpleUnit::Newton),
            Self::Dyne => Some(SimpleUnit::Dyne),
            Self::Pound => Some(SimpleUnit::LbForce),
            Self::Ounce => Some(SimpleUnit::OunceForce),
            Self::Ton => Some(SimpleUnit::TonForce),
            Self::Default | Self::Unknown => None,
        }
    }

    /// The unit string reported for the force unit: the unit's abbreviation (`N`, `dyne`,
    /// `lbforce`, `ounceforce`, `tonforce`). `None` for `Default` and `Unknown`, which name no
    /// unit by themselves (see [`force_unit_string`]).
    #[must_use]
    pub fn unit_string(self) -> Option<&'static str> {
        self.unit().map(SimpleUnit::abbreviation)
    }
}

/// The unit string for a force-unit API value (`getForceUnitString`): `Default` (0) resolves
/// to `active`, the active unit system's force unit; 2 to 6 give their unit's abbreviation.
///
/// # Errors
/// [`UnitError::Internal`] (API code 2) for `Unknown` (1), a value outside 0..=6, or `Default`
/// when there is no active force unit.
pub fn force_unit_string(
    api_value: i32,
    active: Option<ForceUnits>,
) -> Result<&'static str, UnitError> {
    let f = match ForceUnits::from_api(api_value) {
        Some(ForceUnits::Default) => active.ok_or(UnitError::Internal)?,
        Some(f) => f,
        None => return Err(UnitError::Internal),
    };
    f.unit_string().ok_or(UnitError::Internal)
}

/// Default unit strings of the simulation unit systems, per quantity:
/// `(quantity, metric SI, imperial)`.
pub const SIMULATION_SYSTEM_UNITS: [(&str, &str, &str); 13] = [
    ("Length", "mm", "in"),
    ("Mass", "kg", "lbmass"),
    ("Time", "s", "s"),
    ("Force", "N", "lbforce"),
    ("Pressure", "MPa", "psi"),
    ("Temperature", "K", "F"),
    ("Energy", "J", "Btu"),
    ("Power", "W", "Btu/s"),
    ("Acceleration", "m/s^2", "ft/s^2"),
    ("Flow rate", "CMH", "CFM"),
    ("Angle", "deg", "deg"),
    ("Velocity", "m/s", "ft/s"),
    ("Viscosity", "N*s/m^2", "lbforce*s/ft^2"),
];

/// Angle unit of the predefined design systems.
pub const DEFAULT_ANGLE_UNIT: SimpleUnit = SimpleUnit::Degree;

/// The units a context resolves bare numbers and context-dependent names with.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UnitContext {
    /// Active unit system.
    pub system: UnitSystem,
    /// Default length unit (`DefaultDistance`).
    pub length: ComplexUnit,
    /// Default mass unit.
    pub mass: ComplexUnit,
    /// Default angle unit.
    pub angle: ComplexUnit,
    /// Default time unit.
    pub time: ComplexUnit,
    /// Default temperature unit.
    pub temperature: ComplexUnit,
    /// Whether the context carries its unit system: then its default units, and units built
    /// from them, give a unit to a unitless operand beside a dimensioned one and the angle unit
    /// reads trigonometric arguments. A context made only for an expected unit (the units
    /// manager's calls) carries none: see [`UnitContext::without_system`].
    pub has_system: bool,
}

impl UnitContext {
    /// The context of a predefined system. For [`UnitSystem::Custom`] this gives centimetre
    /// and gram; use [`UnitContext::custom`] to choose.
    #[must_use]
    pub fn for_system(system: UnitSystem) -> Self {
        let length = match system.length_unit() {
            Some(u) => u,
            None => ComplexUnit::prefixed(SimpleUnit::Meter, Some(Prefix::Centi)),
        };
        let mass = match system.mass_unit() {
            Some(u) => u,
            None => ComplexUnit::simple(SimpleUnit::Gram),
        };
        Self {
            system,
            length,
            mass,
            angle: ComplexUnit::simple(DEFAULT_ANGLE_UNIT),
            time: ComplexUnit::simple(SimpleUnit::Second),
            temperature: ComplexUnit::simple(if system.is_imperial() {
                SimpleUnit::Fahrenheit
            } else {
                SimpleUnit::Celsius
            }),
            has_system: true,
        }
    }

    /// The same context without its unit system (see [`UnitContext::has_system`]); the default
    /// units stay readable (`DefaultDistance` still names the default length unit).
    #[must_use]
    pub fn without_system(mut self) -> Self {
        self.has_system = false;
        self
    }

    /// A custom context with the given length and mass units.
    #[must_use]
    pub fn custom(length: ComplexUnit, mass: ComplexUnit) -> Self {
        let mut c = Self::for_system(UnitSystem::Custom);
        c.length = length;
        c.mass = mass;
        c
    }

    /// The context's default unit for a dimension, if it has one (none without a unit
    /// system).
    #[must_use]
    pub fn default_for(&self, dims: &Dimensions) -> Option<ComplexUnit> {
        if !self.has_system {
            return None;
        }
        [
            self.length.clone(),
            self.mass.clone(),
            self.angle.clone(),
            self.time.clone(),
            self.temperature.clone(),
        ]
        .into_iter()
        .find(|u| u.dimensions() == *dims)
    }
}

impl Default for UnitContext {
    fn default() -> Self {
        Self::for_system(UnitSystem::CentimeterGram)
    }
}

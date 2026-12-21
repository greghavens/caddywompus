//! The simple units of the parameter unit system.
//!
//! Each simple unit converts to the internal unit of its quantity by
//! `internal = value * conversion + offset`. The internal units are: length cm, mass kg, time s,
//! angle rad, temperature K, current A, amount mol, luminous intensity cd; derived quantities
//! follow (force kg·cm/s², pressure kg/(cm·s²), energy kg·cm²/s², power kg·cm²/s³, volume cm³,
//! speed cm/s, and so on).

use crate::dims::Quantity;

/// Static description of one simple unit.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SimpleUnitDef {
    /// Spelled-out name (for example `inch`).
    pub name: &'static str,
    /// Symbol, also the abbreviation (for example `in`).
    pub symbol: &'static str,
    /// Alternative spelling the parser accepts (for example `"` for the inch).
    pub alternative: Option<&'static str>,
    /// Quantity measured.
    pub quantity: Quantity,
    /// Internal units per one of this unit.
    pub conversion: f64,
    /// Offset added after scaling (non-zero only for Celsius and Fahrenheit).
    pub offset: f64,
    /// Whether magnitude prefixes (`k`, `m`, `M`, ...) may be attached.
    pub supports_magnitude: bool,
}

macro_rules! simple_units {
    ($( $(#[$m:meta])* $variant:ident = ($name:expr, $sym:expr, $alt:expr, $q:ident, $conv:expr, $off:expr, $mag:expr) ),* $(,)?) => {
        /// The simple units.
        #[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
        #[repr(u8)]
        pub enum SimpleUnit {
            $( $(#[$m])* $variant, )*
        }

        /// Definitions, indexed by `SimpleUnit as usize`.
        pub static SIMPLE_UNITS: [SimpleUnitDef; SimpleUnit::COUNT] = [
            $( SimpleUnitDef {
                name: $name,
                symbol: $sym,
                alternative: $alt,
                quantity: Quantity::$q,
                conversion: $conv,
                offset: $off,
                supports_magnitude: $mag,
            }, )*
        ];

        impl SimpleUnit {
            /// All simple units in declaration order.
            pub const ALL: [SimpleUnit; SimpleUnit::COUNT] = [ $( SimpleUnit::$variant, )* ];
        }
    };
}

simple_units! {
    /// Acre.
    Acre = ("acre", "acre", None, Area, 40468564.224, 0.0, false),
    /// Ampere.
    Amp = ("ampere", "A", None, Current, 1.0, 0.0, true),
    /// Standard atmosphere.
    Atm = ("atm", "atm", None, Pressure, 1013.25, 0.0, false),
    /// British thermal unit.
    Btu = ("Btu", "Btu", None, Energy, 10550558.5262, 0.0, false),
    /// Bar.
    Bar = ("bar", "bar", None, Pressure, 1000.0, 0.0, false),
    /// Cubic centimetre per second.
    Ccs = ("ccs", "CCS", None, FlowRate, 1.0, 0.0, false),
    /// Cubic foot per minute.
    Cfm = ("cfm", "CFM", None, FlowRate, 471.9474432, 0.0, false),
    /// Cubic inch per second.
    Cis = ("cis", "CIS", None, FlowRate, 16.387064, 0.0, false),
    /// Cubic metre per hour.
    Cmh = ("cmh", "CMH", None, FlowRate, 277.77777777777777, 0.0, false),
    /// Calorie.
    Calorie = ("calorie", "calorie", None, Energy, 41840.0, 0.0, false),
    /// Candela.
    Candela = ("candela", "cd", None, Luminosity, 1.0, 0.0, true),
    /// Degree Celsius.
    Celsius = ("celsius", "C", None, Temperature, 1.0, 273.15, false),
    /// Circular mil.
    CircularMil = (names::CIRCULAR_MIL.0, names::CIRCULAR_MIL.1, None, Area, 5.067074791e-06, 0.0, false),
    /// Coulomb.
    Coulomb = ("coulomb", "coulomb", None, Charge, 1.0, 0.0, true),
    /// US cup.
    Cup = ("cup", "cup", None, Volume, 236.5882365, 0.0, false),
    /// Degree of angle.
    Degree = ("degree", "deg", None, Angle, 0.017453292519943295, 0.0, false),
    /// Dollar.
    Dollar = ("dollar", "dol", Some("$"), Currency, 1.0, 0.0, false),
    /// Dyne.
    Dyne = ("dyne", "dyne", None, Force, 0.001, 0.0, false),
    /// Erg.
    Erg = ("erg", "erg", None, Energy, 0.001, 0.0, false),
    /// Exposure value.
    ExposureValue = ("EV", "EV", None, Luminosity, 1.0, 0.0, false),
    /// Farad.
    Farad = ("farad", "farad", None, Capacitance, 0.0001, 0.0, true),
    /// Degree Fahrenheit.
    Fahrenheit = (names::FAHRENHEIT_NAME, "F", None, Temperature, 0.5555555555555556, 255.3722222222222, false),
    /// Foot per second.
    FeetPerSecond = ("fps", "fps", None, Speed, 30.48, 0.0, false),
    /// Foot.
    Foot = ("foot", "ft", None, Length, 30.48, 0.0, false),
    /// Foot of water.
    FtH2O = ("ftH2O", "ftH2O", None, Pressure, 29.8906692, 0.0, false),
    /// Foot per minute.
    FtPerMin = ("ftpm", "ftpm", None, Speed, 0.508, 0.0, false),
    /// US gallon per minute.
    Gpm = ("gpm", "GPM", None, FlowRate, 63.090196399999996, 0.0, false),
    /// US gallon.
    Gallon = ("gallon", "gal", None, Volume, 3785.411784, 0.0, false),
    /// Gamma (nanotesla).
    Gamma = ("gamma", "gamma", None, MagneticField, 1e-09, 0.0, false),
    /// Gauss.
    Gauss = ("gauss", "gauss", None, MagneticField, 0.0001, 0.0, false),
    /// Grad.
    Grad = ("grad", "grad", None, Angle, 0.015707963267948967, 0.0, false),
    /// Gram.
    Gram = ("gram", "g", None, Mass, 0.001, 0.0, true),
    /// Henry.
    Henry = ("henry", "H", None, Inductance, 10000.0, 0.0, true),
    /// Hertz.
    Hertz = ("hertz", "Hz", None, Frequency, 1.0, 0.0, true),
    /// Horsepower.
    HorsePower = (names::HORSEPOWER_NAME, "hp", None, Power, 7456998.71582, 0.0, false),
    /// Hour.
    Hour = ("hour", "hr", None, Time, 3600.0, 0.0, false),
    /// Inch of water.
    InH2O = ("inH2O", "inH2O", None, Pressure, 2.4908891, 0.0, false),
    /// Inch of mercury.
    InHg = ("inHg", "inHg", None, Pressure, 33.86388, 0.0, false),
    /// Inch per minute.
    InPerMin = ("inpm", "inpm", None, Speed, 0.042333333333333334, 0.0, false),
    /// Inch.
    Inch = ("inch", "in", Some("\""), Length, 2.54, 0.0, false),
    /// Joule.
    Joule = ("joule", "J", None, Energy, 10000.0, 0.0, true),
    /// Kilopound per square inch.
    Ksi = ("ksi", "ksi", None, Pressure, 68947.57293178, 0.0, false),
    /// Kelvin.
    Kelvin = ("kelvin", "K", None, Temperature, 1.0, 0.0, true),
    /// Knot.
    Knot = ("Knots", "knots", None, Speed, 51.44444444444444, 0.0, false),
    /// Litre per hour.
    Lph = ("lph", "LPH", None, FlowRate, 0.2777777777777778, 0.0, false),
    /// Pound-force.
    LbForce = ("lbforce", "lbforce", None, Force, 444.82216152605, 0.0, false),
    /// Litre.
    Liter = ("liter", "l", None, Volume, 1000.0, 0.0, true),
    /// Lumen.
    Lumen = ("lumen", "lm", None, LuminousFlux, 1.0, 0.0, true),
    /// Lux.
    Lux = ("lux", "lx", None, Illuminance, 0.0001, 0.0, true),
    /// Millimetre per minute.
    MmPerMin = ("mmpm", "mmpm", None, Speed, 0.0016666666666666668, 0.0, false),
    /// Metre per minute.
    MPerMin = ("mpm", "mpm", None, Speed, 1.6666666666666667, 0.0, false),
    /// Maxwell.
    Maxwell = ("maxwell", "maxwell", None, MagneticFlux, 0.0001, 0.0, false),
    /// Metre.
    Meter = ("meter", "m", None, Length, 100.0, 0.0, true),
    /// Metre per second.
    MetersPerSecond = ("mps", "mps", None, Speed, 100.0, 0.0, false),
    /// Mho.
    Mho = ("mho", "mho", None, Conductance, 0.0001, 0.0, false),
    /// Micron.
    Micron = ("micron", "micron", None, Length, 0.0001, 0.0, false),
    /// Mil (thousandth of an inch).
    Mil = ("mil", "mil", None, Length, 0.00254, 0.0, false),
    /// Mile.
    Mile = ("mile", "mi", None, Length, 160934.4, 0.0, false),
    /// Mile per hour.
    MilesPerHour = ("mph", "mph", None, Speed, 44.704, 0.0, false),
    /// Minute.
    Minute = ("minute", "min", None, Time, 60.0, 0.0, false),
    /// Mole.
    Mole = ("Mole", "mole", None, Substance, 1.0, 0.0, true),
    /// Nautical mile.
    NauticalMile = (names::NAUTICAL_MILE.0, names::NAUTICAL_MILE.1, None, Length, 185200.0, 0.0, false),
    /// Newton.
    Newton = ("newton", "N", None, Force, 100.0, 0.0, true),
    /// Oersted.
    Oersted = ("oersted", "oersted", None, MagnetizingField, 0.79577472, 0.0, false),
    /// Ohm.
    Ohm = ("ohm", "ohm", None, Resistance, 10000.0, 0.0, true),
    /// Ounce-force.
    OunceForce = ("ounceforce", "ounceforce", None, Force, 27.801385095, 0.0, false),
    /// Ounce (mass).
    OunceMass = (names::OUNCE_MASS, names::OUNCE_MASS, None, Mass, 0.028349523125, 0.0, false),
    /// US fluid ounce.
    OunceVolume = ("fl_oz", "fl_oz", None, Volume, 29.5735295625, 0.0, false),
    /// Pound per square foot.
    Psf = ("psf", "psf", None, Pressure, 0.47880259, 0.0, false),
    /// Pound per square inch.
    Psi = ("psi", "psi", None, Pressure, 68.94757293178, 0.0, false),
    /// Pascal.
    Pascal = ("pascal", "Pa", None, Pressure, 0.01, 0.0, true),
    /// Percent.
    Percentage = ("percent", "%", None, Percentage, 0.01, 0.0, false),
    /// Pieces.
    Pieces = ("pieces", "pcs", None, Pieces, 1.0, 0.0, false),
    /// US pint.
    Pint = ("pint", "pt", None, Volume, 473.176473, 0.0, false),
    /// Poise.
    Poise = ("poise", "poise", None, Viscosity, 0.001, 0.0, false),
    /// Pound (mass).
    PoundMass = ("lbmass", "lbmass", None, Mass, 0.45359237, 0.0, false),
    /// US quart.
    Quart = ("quart", "qt", None, Volume, 946.352946, 0.0, false),
    /// Radian.
    Radian = ("radian", "rad", None, Angle, 1.0, 0.0, true),
    /// Degree Rankine.
    Rankine = ("rankine", "R", None, Temperature, 0.5555555555555556, 0.0, false),
    /// Revolution per minute.
    Rpm = ("rpm", "rpm", None, AngularVelocity, 0.10471975511965977, 0.0, false),
    /// Second.
    Second = ("second", "s", None, Time, 1.0, 0.0, true),
    /// Siemens.
    Siemens = ("siemens", "S", None, Conductance, 0.0001, 0.0, true),
    /// Slug.
    Slug = ("slug", "slug", None, Mass, 14.5939029372, 0.0, false),
    /// Steradian.
    Steradian = (names::STERADIAN_NAME, "sr", None, SolidAngle, 1.0, 0.0, true),
    /// Tesla.
    Tesla = ("tesla", "T", None, MagneticField, 1.0, 0.0, true),
    /// Ton-force (short ton).
    TonForce = (names::TON_FORCE, names::TON_FORCE, None, Force, 889644.3230521, 0.0, false),
    /// Ton (short ton, mass).
    TonMass = ("tonmass", "tonmass", None, Mass, 907.18474, 0.0, false),
    /// Volt.
    Volt = ("volt", "V", None, ElectromotiveForce, 10000.0, 0.0, true),
    /// Watt.
    Watt = ("watt", "W", None, Power, 10000.0, 0.0, true),
    /// Weber.
    Weber = ("weber", "Wb", None, MagneticFlux, 10000.0, 0.0, true),
    /// Yard.
    Yard = ("yard", "yd", None, Length, 91.44, 0.0, false),
    /// Metre of water.
    MH2O = ("mH2O", "mH2O", None, Pressure, 98.0665, 0.0, false),
    /// Millimetre of mercury.
    MmHg = ("mmHg", "mmHg", None, Pressure, 1.33322387415, 0.0, false),
}

/// Spellings that are not confirmed against the reference (see `UNCERTAIN.md`). Each is the
/// most plausible choice and is isolated here.
pub mod names {
    /// Name and symbol of the circular mil.
    pub const CIRCULAR_MIL: (&str, &str) = ("circularmil", "cmil");
    /// Name and symbol of the nautical mile.
    pub const NAUTICAL_MILE: (&str, &str) = ("nauticalmile", "nmi");
    /// Name of the degree Fahrenheit (its symbol is `F`).
    pub const FAHRENHEIT_NAME: &str = "fahrenheit";
    /// Name of the horsepower (its symbol is `hp`).
    pub const HORSEPOWER_NAME: &str = "horsepower";
    /// Name of the steradian (its symbol is `sr`).
    pub const STERADIAN_NAME: &str = "steradian";
    /// Name and symbol of the ounce (mass).
    pub const OUNCE_MASS: &str = "ouncemass";
    /// Name and symbol of the ton-force (the ounce-force is confirmed as `ounceforce`).
    pub const TON_FORCE: &str = "tonforce";
}

impl SimpleUnit {
    /// Number of simple units.
    pub const COUNT: usize = 93;

    /// The unit's definition.
    #[inline]
    #[must_use]
    pub fn def(self) -> &'static SimpleUnitDef {
        &SIMPLE_UNITS[self as usize]
    }

    /// Internal units per one of this unit.
    #[inline]
    #[must_use]
    pub fn conversion(self) -> f64 {
        self.def().conversion
    }

    /// Offset to internal units.
    #[inline]
    #[must_use]
    pub fn offset(self) -> f64 {
        self.def().offset
    }

    /// The quantity the unit measures.
    #[inline]
    #[must_use]
    pub fn quantity(self) -> Quantity {
        self.def().quantity
    }

    /// The abbreviation (the symbol string), as used in canonical unit text.
    #[inline]
    #[must_use]
    pub fn abbreviation(self) -> &'static str {
        self.def().symbol
    }

    /// The spelled-out name.
    #[inline]
    #[must_use]
    pub fn name(self) -> &'static str {
        self.def().name
    }

    /// Converts a value in this unit to internal units (offset applied).
    #[inline]
    #[must_use]
    pub fn to_internal(self, v: f64) -> f64 {
        let d = self.def();
        v * d.conversion + d.offset
    }

    /// Converts an internal value to this unit (offset applied).
    #[inline]
    #[must_use]
    pub fn from_internal(self, v: f64) -> f64 {
        let d = self.def();
        (v - d.offset) / d.conversion
    }

    /// Converts to internal units without the offset (for differences).
    #[inline]
    #[must_use]
    pub fn to_internal_no_offset(self, v: f64) -> f64 {
        v * self.def().conversion
    }

    /// Converts from internal units without the offset (for differences).
    #[inline]
    #[must_use]
    pub fn from_internal_no_offset(self, v: f64) -> f64 {
        v / self.def().conversion
    }
}

//! The simple units of the parameter unit system.
//!
//! Each simple unit converts to the internal unit of its quantity by
//! `internal = value * conversion + offset`. The internal units are: length cm, mass kg, time s,
//! angle rad, temperature K, current A, amount mol, luminous intensity cd; derived quantities
//! follow (force kg·cm/s², pressure kg/(cm·s²), energy kg·cm²/s², power kg·cm²/s³, volume cm³,
//! speed cm/s, and so on).
//!
//! Every unit has four spellings the parser looks up (name, abbreviation, display symbol and
//! alternative name; the last two are often empty), whether it accepts magnitude prefixes, and
//! whether it is a base unit (a unit of one of the base quantities: length, mass, time, angle,
//! temperature, current, amount, luminous intensity, currency, percentage, pieces). Canonical
//! unit text writes derived units before base units.

use crate::dims::Quantity;

/// Static description of one simple unit.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SimpleUnitDef {
    /// Spelled-out name (for example `inch`).
    pub name: &'static str,
    /// Abbreviation, as used in canonical unit text (for example `in`).
    pub abbreviation: &'static str,
    /// Display symbol, also a spelling the parser accepts (for example `"` for the inch).
    pub symbol: Option<&'static str>,
    /// Alternative name the parser accepts (for example `ccs` for `CCS`).
    pub alternative: Option<&'static str>,
    /// Quantity measured.
    pub quantity: Quantity,
    /// Internal units per one of this unit.
    pub conversion: f64,
    /// Offset added after scaling (non-zero only for Celsius and Fahrenheit).
    pub offset: f64,
    /// Whether magnitude prefixes (`k`, `m`, `M`, ...) may be attached.
    pub supports_magnitude: bool,
    /// Whether the unit measures a base quantity.
    pub base: bool,
}

macro_rules! simple_units {
    ($( $(#[$m:meta])* $variant:ident = ($name:expr, $abbr:expr, $sym:expr, $alt:expr, $q:ident, $conv:expr, $off:expr, $mag:expr, $base:expr) ),* $(,)?) => {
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
                abbreviation: $abbr,
                symbol: $sym,
                alternative: $alt,
                quantity: Quantity::$q,
                conversion: $conv,
                offset: $off,
                supports_magnitude: $mag,
                base: $base,
            }, )*
        ];

        impl SimpleUnit {
            /// All simple units in declaration order.
            pub const ALL: [SimpleUnit; SimpleUnit::COUNT] = [ $( SimpleUnit::$variant, )* ];
        }
    };
}

#[rustfmt::skip]
simple_units! {
    /// Acre.
    Acre = ("acre", "acre", None, None, Area, 40468564.224, 0.0, false, false),
    /// Ampere.
    Amp = ("ampere", "A", None, None, Current, 1.0, 0.0, true, true),
    /// Standard atmosphere.
    Atm = ("Atmospheres", "atm", None, Some("atm"), Pressure, 1013.25, 0.0, false, false),
    /// British thermal unit.
    Btu = ("BritishThermalUnit", "Btu", None, Some("Btu"), Energy, 10550558.5262, 0.0, false, false),
    /// Bar.
    Bar = ("bar", "bar", None, None, Pressure, 1000.0, 0.0, true, false),
    /// Cubic centimetre per second.
    Ccs = ("CubicCentimetersPerSecond", "CCS", None, Some("ccs"), FlowRate, 1.0, 0.0, true, false),
    /// Cubic foot per minute.
    Cfm = ("CubicFeetPerMinute", "CFM", None, Some("cfm"), FlowRate, 471.9474432, 0.0, true, false),
    /// Cubic inch per second.
    Cis = ("CubicInchesPerSecond", "CIS", None, Some("cis"), FlowRate, 16.387064, 0.0, true, false),
    /// Cubic metre per hour.
    Cmh = ("CubicMetersPerHour", "CMH", None, Some("cmh"), FlowRate, 277.77777777777777, 0.0, true, false),
    /// Calorie.
    Calorie = ("calorie", "calorie", None, None, Energy, 41840.0, 0.0, false, false),
    /// Candela.
    Candela = ("candela", "cd", None, None, Luminosity, 1.0, 0.0, true, true),
    /// Degree Celsius.
    Celsius = ("celsius", "C", None, None, Temperature, 1.0, 273.15, false, true),
    /// Circular mil.
    CircularMil = ("circular_mil", "circular_mil", None, None, Area, 5.067074791e-06, 0.0, false, false),
    /// Coulomb.
    Coulomb = ("coulomb", "coulomb", None, None, Charge, 1.0, 0.0, true, false),
    /// US cup.
    Cup = ("cup", "cup", None, None, Volume, 236.5882365, 0.0, false, false),
    /// Degree of angle.
    Degree = ("degree", "deg", Some("°"), None, Angle, 0.017453292519943295, 0.0, false, true),
    /// Dollar.
    Dollar = ("dollar", "dol", Some("$"), None, Currency, 1.0, 0.0, false, true),
    /// Dyne.
    Dyne = ("dyne", "dyne", None, None, Force, 0.001, 0.0, false, false),
    /// Erg.
    Erg = ("erg", "erg", None, None, Energy, 0.001, 0.0, false, false),
    /// Exposure value.
    ExposureValue = ("ExposureValue", "EV", None, None, Luminosity, 1.0, 0.0, true, true),
    /// Farad.
    Farad = ("farad", "farad", None, None, Capacitance, 0.0001, 0.0, true, false),
    /// Degree Fahrenheit.
    Fahrenheit = ("farenheit", "F", None, None, Temperature, 0.5555555555555556, 255.3722222222222, false, true),
    /// Foot per second.
    FeetPerSecond = ("FeetPerSecond", "fps", None, None, Speed, 30.48, 0.0, false, false),
    /// Foot.
    Foot = ("foot", "ft", None, None, Length, 30.48, 0.0, false, true),
    /// Foot of water.
    FtH2O = ("FeetOfWater", "ftH2O", None, Some("ftH2O"), Pressure, 29.8906692, 0.0, false, false),
    /// Foot per minute.
    FtPerMin = ("FeetPerMinute", "ftpm", None, None, Speed, 0.508, 0.0, false, false),
    /// US gallon per minute.
    Gpm = ("GallonsPerMinute", "GPM", None, Some("gpm"), FlowRate, 63.090196399999996, 0.0, true, false),
    /// US gallon.
    Gallon = ("gallon", "gal", None, None, Volume, 3785.411784, 0.0, false, false),
    /// Gamma (nanotesla).
    Gamma = ("gamma", "gamma", None, None, MagneticField, 1e-09, 0.0, false, false),
    /// Gauss.
    Gauss = ("gauss", "gauss", None, None, MagneticField, 0.0001, 0.0, false, false),
    /// Grad.
    Grad = ("grad", "grad", None, None, Angle, 0.015707963267948967, 0.0, false, true),
    /// Gram.
    Gram = ("gram", "g", None, None, Mass, 0.001, 0.0, true, true),
    /// Henry.
    Henry = ("henry", "H", None, None, Inductance, 10000.0, 0.0, true, false),
    /// Hertz.
    Hertz = ("hertz", "Hz", None, None, Frequency, 1.0, 0.0, true, false),
    /// Horsepower.
    HorsePower = ("horsepower", "hp", None, None, Power, 7456998.71582, 0.0, false, false),
    /// Hour.
    Hour = ("hour", "hr", None, None, Time, 3600.0, 0.0, false, true),
    /// Inch of water.
    InH2O = ("InchesOfWater", "inH2O", None, Some("inH2O"), Pressure, 2.4908891, 0.0, false, false),
    /// Inch of mercury.
    InHg = ("InchesOfMercury", "inHg", None, Some("inHg"), Pressure, 33.86388, 0.0, false, false),
    /// Inch per minute.
    InPerMin = ("InchesPerMinute", "inpm", None, None, Speed, 0.042333333333333334, 0.0, false, false),
    /// Inch.
    Inch = ("inch", "in", Some("\""), None, Length, 2.54, 0.0, false, true),
    /// Joule.
    Joule = ("joule", "J", None, None, Energy, 10000.0, 0.0, true, false),
    /// Kilopound per square inch.
    Ksi = ("KilopoundsPerSquareInch", "ksi", None, Some("ksi"), Pressure, 68947.57293178, 0.0, false, false),
    /// Kelvin.
    Kelvin = ("kelvin", "K", None, None, Temperature, 1.0, 0.0, true, true),
    /// Knot.
    Knot = ("Knots", "knots", None, None, Speed, 51.44444444444444, 0.0, false, false),
    /// Litre per hour.
    Lph = ("LitersPerHour", "LPH", None, Some("lph"), FlowRate, 0.2777777777777778, 0.0, true, false),
    /// Pound-force.
    LbForce = ("lbforce", "lbforce", None, None, Force, 444.82216152605, 0.0, false, false),
    /// Litre.
    Liter = ("liter", "l", None, None, Volume, 1000.0, 0.0, true, false),
    /// Lumen.
    Lumen = ("lumen", "lm", None, None, LuminousFlux, 1.0, 0.0, true, false),
    /// Lux.
    Lux = ("lux", "lx", None, None, Illuminance, 0.0001, 0.0, true, false),
    /// Millimetre per minute.
    MmPerMin = ("MillimetersPerMinute", "mmpm", None, None, Speed, 0.0016666666666666668, 0.0, false, false),
    /// Metre per minute.
    MPerMin = ("MetersPerMinute", "mpm", None, None, Speed, 1.6666666666666667, 0.0, false, false),
    /// Maxwell.
    Maxwell = ("maxwell", "maxwell", None, None, MagneticFlux, 0.0001, 0.0, false, false),
    /// Metre.
    Meter = ("meter", "m", None, None, Length, 100.0, 0.0, true, true),
    /// Metre per second.
    MetersPerSecond = ("MetersPerSecond", "mps", None, None, Speed, 100.0, 0.0, true, false),
    /// Mho.
    Mho = ("mho", "mho", None, None, Conductance, 0.0001, 0.0, true, false),
    /// Micron.
    Micron = ("micron", "micron", Some("µ"), None, Length, 0.0001, 0.0, false, true),
    /// Mil (thousandth of an inch).
    Mil = ("mil", "mil", None, None, Length, 0.00254, 0.0, false, true),
    /// Mile.
    Mile = ("mile", "mi", None, None, Length, 160934.4, 0.0, false, true),
    /// Mile per hour.
    MilesPerHour = ("MilesPerHour", "mph", None, None, Speed, 44.704, 0.0, false, false),
    /// Minute.
    Minute = ("minute", "min", None, None, Time, 60.0, 0.0, false, true),
    /// Mole.
    Mole = ("Mole", "mole", None, None, Substance, 1.0, 0.0, true, true),
    /// Nautical mile.
    NauticalMile = ("nauticalMile", "nauticalMile", None, None, Length, 185200.0, 0.0, false, true),
    /// Newton.
    Newton = ("newton", "N", None, None, Force, 100.0, 0.0, true, false),
    /// Oersted.
    Oersted = ("oersted", "oersted", None, None, MagnetizingField, 0.79577472, 0.0, true, false),
    /// Ohm.
    Ohm = ("ohm", "ohm", None, None, Resistance, 10000.0, 0.0, true, false),
    /// Ounce-force.
    OunceForce = ("ounceforce", "ounceforce", None, None, Force, 27.801385095, 0.0, false, false),
    /// Ounce (mass).
    OunceMass = ("ouncemass", "ouncemass", None, None, Mass, 0.028349523125, 0.0, false, true),
    /// US fluid ounce.
    OunceVolume = ("FluidOunce", "fl_oz", None, Some("ouncevolume"), Volume, 29.5735295625, 0.0, false, false),
    /// Pound per square foot.
    Psf = ("PoundsPerSquareFoot", "psf", None, Some("psf"), Pressure, 0.47880259, 0.0, false, false),
    /// Pound per square inch.
    Psi = ("PoundsPerSquareInch", "psi", None, Some("psi"), Pressure, 68.94757293178, 0.0, false, false),
    /// Pascal.
    Pascal = ("pascal", "Pa", None, None, Pressure, 0.01, 0.0, true, false),
    /// Percent.
    Percentage = ("percent", "%", None, None, Percentage, 0.01, 0.0, false, true),
    /// Pieces.
    Pieces = ("pieces", "pcs", None, None, Pieces, 1.0, 0.0, false, true),
    /// US pint.
    Pint = ("pint", "pt", None, None, Volume, 473.176473, 0.0, false, false),
    /// Poise.
    Poise = ("poise", "poise", None, None, Viscosity, 0.001, 0.0, true, false),
    /// Pound (mass).
    PoundMass = ("lbmass", "lbmass", None, None, Mass, 0.45359237, 0.0, false, true),
    /// US quart.
    Quart = ("quart", "qt", None, None, Volume, 946.352946, 0.0, false, false),
    /// Radian.
    Radian = ("radian", "rad", None, None, Angle, 1.0, 0.0, false, true),
    /// Degree Rankine.
    Rankine = ("rankine", "R", None, None, Temperature, 0.5555555555555556, 0.0, false, true),
    /// Revolution per minute.
    Rpm = ("RevolutionsPerMinute", "rpm", None, Some("rpm"), AngularVelocity, 0.10471975511965977, 0.0, true, false),
    /// Second.
    Second = ("second", "s", None, None, Time, 1.0, 0.0, true, true),
    /// Siemens.
    Siemens = ("siemens", "S", None, None, Conductance, 0.0001, 0.0, true, false),
    /// Slug.
    Slug = ("slug", "slug", None, None, Mass, 14.5939029372, 0.0, false, true),
    /// Steradian.
    Steradian = ("steradian", "sr", None, None, SolidAngle, 1.0, 0.0, true, false),
    /// Tesla.
    Tesla = ("tesla", "T", None, None, MagneticField, 1.0, 0.0, true, false),
    /// Ton-force (short ton).
    TonForce = ("tonforce", "tonforce", None, None, Force, 889644.3230521, 0.0, false, false),
    /// Ton (short ton, mass).
    TonMass = ("tonmass", "tonmass", None, None, Mass, 907.18474, 0.0, false, true),
    /// Volt.
    Volt = ("volt", "V", None, None, ElectromotiveForce, 10000.0, 0.0, true, false),
    /// Watt.
    Watt = ("watt", "W", None, None, Power, 10000.0, 0.0, true, false),
    /// Weber.
    Weber = ("weber", "Wb", None, None, MagneticFlux, 10000.0, 0.0, true, false),
    /// Yard.
    Yard = ("yard", "yd", None, None, Length, 91.44, 0.0, false, true),
    /// Metre of water.
    MH2O = ("MetersOfWater", "mH2O", None, Some("mH2O"), Pressure, 98.0665, 0.0, true, false),
    /// Millimetre of mercury.
    MmHg = ("MillimetersOfMercury", "mmHg", None, Some("mmHg"), Pressure, 1.33322387415, 0.0, false, false),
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
        self.def().abbreviation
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

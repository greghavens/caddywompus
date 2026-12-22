//! Units of the CAM expression language.
//!
//! Every quantity evaluates in one fixed base unit (mm, deg, s, mm/min, rpm, ...),
//! independent of document units. A number that carries a unit evaluates to
//! `(v - offset(unit)) * factor(unit -> base)`.
//!
//! The factors the specification pins bit for bit are used as given (inch to mm 25.4, foot to
//! mm 304.79999999999995, radian to degree 57.29577951308232, pound to kg 0.45359237,
//! horsepower to W 745.699872, Fahrenheit to Celsius 0.555556 with offset 32, cubic feet per
//! minute to l/min 28.316846591999987, psi to bar 0.06894757293178307, foot-pound to Nm
//! 1.3558179470028389). Square and cubic inches have no factor towards the metric base unit,
//! so their literals evaluate to an invalid value. The yard is 914.4 exactly (not three
//! stored feet); the remaining factors follow from the unit definitions. Spellings are
//! case-sensitive (`m` is the metre, `M` the minute; `min` is also a minute); there is no
//! micrometre, no square or cubic millimetre, and no `sec`, `hr` or `lbs`.

/// Quantity kind of a unit.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Quantity {
    /// Rotational speed (base rpm).
    RotationalSpeed,
    /// Linear velocity (base mm/min).
    LinearVelocity,
    /// Length (base mm).
    Length,
    /// Angle (base degrees).
    Angle,
    /// Time (base s).
    Time,
    /// Mass (base kg).
    Mass,
    /// Power (base W).
    Power,
    /// Percent (base %).
    Percent,
    /// Temperature (base degrees C).
    Temperature,
    /// Flow (base l/min).
    Flow,
    /// Electric current.
    Current,
    /// Voltage.
    Voltage,
    /// Area (base cm^2).
    Area,
    /// Volume (base cm^3).
    Volume,
    /// Pressure (base bar).
    Pressure,
    /// Torque (base Nm).
    Torque,
    /// Hardness (no conversion between scales).
    Hardness,
}

macro_rules! units {
    ($( $variant:ident = $id:expr, $short:expr, $q:ident ;)+) => {
        /// A unit of the CAM expression language, with its numeric id.
        #[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
        pub enum Unit {
            $(
                #[doc = concat!("`", $short, "`")]
                $variant
            ),+
        }

        impl Unit {
            /// Every unit in id order.
            pub const ALL: &'static [Unit] = &[$(Unit::$variant),+];

            /// Numeric unit id.
            #[must_use]
            pub const fn id(self) -> u32 {
                match self { $(Unit::$variant => $id),+ }
            }

            /// Short name.
            #[must_use]
            pub const fn short_name(self) -> &'static str {
                match self { $(Unit::$variant => $short),+ }
            }

            /// Quantity kind.
            #[must_use]
            pub const fn quantity(self) -> Quantity {
                match self { $(Unit::$variant => Quantity::$q),+ }
            }

            /// The unit with that id.
            #[must_use]
            pub fn from_id(id: u32) -> Option<Unit> {
                Unit::ALL.iter().copied().find(|u| u.id() == id)
            }
        }
    };
}

units! {
    Rph = 1, "rph", RotationalSpeed;
    Rpm = 2, "rpm", RotationalSpeed;
    Rps = 3, "rps", RotationalSpeed;
    DegPerMin = 4, "deg/min", RotationalSpeed;
    DegPerSec = 5, "deg/s", RotationalSpeed;
    MmPerMin = 6, "mm/min", LinearVelocity;
    MmPerSec = 7, "mm/s", LinearVelocity;
    InPerMin = 8, "in/min", LinearVelocity;
    InPerSec = 9, "in/s", LinearVelocity;
    CmPerMin = 10, "cm/min", LinearVelocity;
    CmPerSec = 11, "cm/s", LinearVelocity;
    MPerMin = 12, "m/min", LinearVelocity;
    MPerSec = 13, "m/s", LinearVelocity;
    FtPerMin = 14, "ft/min", LinearVelocity;
    FtPerSec = 15, "ft/s", LinearVelocity;
    Mm = 16, "mm", Length;
    Cm = 17, "cm", Length;
    M = 18, "m", Length;
    Km = 19, "km", Length;
    Mil = 20, "mil", Length;
    In = 21, "in", Length;
    Ft = 22, "ft", Length;
    Yd = 23, "yd", Length;
    Rad = 24, "rad", Angle;
    Deg = 25, "deg", Angle;
    Ms = 26, "ms", Time;
    S = 27, "s", Time;
    Minute = 28, "M", Time;
    Hour = 29, "h", Time;
    Day = 30, "D", Time;
    Tonne = 31, "t", Mass;
    Kg = 32, "kg", Mass;
    G = 33, "g", Mass;
    Mg = 34, "mg", Mass;
    Lb = 35, "lb", Mass;
    Oz = 36, "oz", Mass;
    W = 37, "W", Power;
    Kw = 38, "kW", Power;
    Hp = 39, "hp", Power;
    Percent = 40, "%", Percent;
    Celsius = 41, "C", Temperature;
    Fahrenheit = 42, "F", Temperature;
    LPerMin = 43, "l/min", Flow;
    Ft3PerMin = 44, "ft\u{b3}/min", Flow;
    Ampere = 45, "A", Current;
    Volt = 46, "V", Voltage;
    Cm2 = 47, "cm\u{b2}", Area;
    In2 = 48, "in\u{b2}", Area;
    Cm3 = 49, "cm\u{b3}", Volume;
    In3 = 50, "in\u{b3}", Volume;
    Bar = 51, "bar", Pressure;
    Psi = 52, "psi", Pressure;
    Nm = 53, "Nm", Torque;
    FtLb = 54, "ftlb", Torque;
    Hra = 55, "HRA", Hardness;
    Hrc = 56, "HRC", Hardness;
    Hrb = 57, "HRB", Hardness;
    Hb = 58, "HB", Hardness;
    Hbw = 59, "HBW", Hardness;
    Hv = 60, "HV", Hardness;
}

impl Quantity {
    /// The base unit every value of this quantity evaluates to.
    #[must_use]
    pub const fn base_unit(self) -> Unit {
        match self {
            Quantity::RotationalSpeed => Unit::Rpm,
            Quantity::LinearVelocity => Unit::MmPerMin,
            Quantity::Length => Unit::Mm,
            Quantity::Angle => Unit::Deg,
            Quantity::Time => Unit::S,
            Quantity::Mass => Unit::Kg,
            Quantity::Power => Unit::W,
            Quantity::Percent => Unit::Percent,
            Quantity::Temperature => Unit::Celsius,
            Quantity::Flow => Unit::LPerMin,
            Quantity::Current => Unit::Ampere,
            Quantity::Voltage => Unit::Volt,
            Quantity::Area => Unit::Cm2,
            Quantity::Volume => Unit::Cm3,
            Quantity::Pressure => Unit::Bar,
            Quantity::Torque => Unit::Nm,
            Quantity::Hardness => Unit::Hra,
        }
    }
}

/// The unit a value carrying `unit` evaluates to: the quantity base unit, except that hardness
/// scales, current and voltage are their own base (they convert only to themselves).
#[must_use]
pub fn evaluation_base(unit: Unit) -> Unit {
    match unit.quantity() {
        Quantity::Hardness | Quantity::Current | Quantity::Voltage => unit,
        q => q.base_unit(),
    }
}

/// Inch to millimetre.
pub const IN_TO_MM: f64 = 25.4;
/// Foot to millimetre (not 304.8: the stored constant).
pub const FT_TO_MM: f64 = 304.799_999_999_999_95;
/// Millimetre to inch.
pub const MM_TO_IN: f64 = 0.039_370_078_740_157_48;
/// Radian to degree.
pub const RAD_TO_DEG: f64 = 57.295_779_513_082_32;
/// Degree to radian.
pub const DEG_TO_RAD: f64 = 0.017_453_292_519_943_295;
/// Pound to kilogram.
pub const LB_TO_KG: f64 = 0.453_592_37;
/// Horsepower to watt.
pub const HP_TO_W: f64 = 745.699_872;
/// Fahrenheit to Celsius scale (six digits, applied after subtracting 32).
pub const F_TO_C: f64 = 0.555_556;
/// Celsius to Fahrenheit scale.
pub const C_TO_F: f64 = 1.8;
/// Cubic feet per minute to litres per minute.
pub const CFM_TO_LPM: f64 = 28.316_846_591_999_987;
/// psi to bar.
pub const PSI_TO_BAR: f64 = 0.068_947_572_931_783_07;
/// Foot-pound to newton-metre.
pub const FTLB_TO_NM: f64 = 1.355_817_947_002_838_9;
/// Square centimetre to square inch (one way only).
pub const CM2_TO_IN2: f64 = 0.155_003;
/// Cubic centimetre to cubic inch (one way only).
pub const CM3_TO_IN3: f64 = 0.061_023_7;

/// Factor from `unit` to the base unit of its quantity; NaN when there is none.
fn to_base(unit: Unit) -> f64 {
    use Unit::*;
    match unit {
        Rph => 1.0 / 60.0,
        Rpm => 1.0,
        Rps => 60.0,
        DegPerMin => 1.0 / 360.0,
        DegPerSec => 60.0 / 360.0,
        MmPerMin => 1.0,
        MmPerSec => 60.0,
        InPerMin => IN_TO_MM,
        InPerSec => IN_TO_MM * 60.0,
        CmPerMin => 10.0,
        CmPerSec => 600.0,
        MPerMin => 1000.0,
        MPerSec => 60_000.0,
        FtPerMin => FT_TO_MM,
        FtPerSec => FT_TO_MM * 60.0,
        Mm => 1.0,
        Cm => 10.0,
        M => 1000.0,
        Km => 1_000_000.0,
        Mil => IN_TO_MM / 1000.0,
        In => IN_TO_MM,
        Ft => FT_TO_MM,
        Yd => 914.4,
        Rad => RAD_TO_DEG,
        Deg => 1.0,
        Ms => 0.001,
        S => 1.0,
        Minute => 60.0,
        Hour => 3600.0,
        Day => 86_400.0,
        Tonne => 1000.0,
        Kg => 1.0,
        G => 0.001,
        Mg => 0.000_001,
        Lb => LB_TO_KG,
        Oz => LB_TO_KG / 16.0,
        W => 1.0,
        Kw => 1000.0,
        Hp => HP_TO_W,
        Percent => 1.0,
        Celsius => 1.0,
        Fahrenheit => F_TO_C,
        LPerMin => 1.0,
        Ft3PerMin => CFM_TO_LPM,
        Ampere | Volt => 1.0,
        Cm2 => 1.0,
        In2 => f64::NAN,
        Cm3 => 1.0,
        In3 => f64::NAN,
        Bar => 1.0,
        Psi => PSI_TO_BAR,
        Nm => 1.0,
        FtLb => FTLB_TO_NM,
        Hra | Hrc | Hrb | Hb | Hbw | Hv => f64::NAN,
    }
}

/// Offset subtracted before applying the factor (only Fahrenheit has one).
#[must_use]
pub fn conversion_offset(unit: Unit) -> f64 {
    if unit == Unit::Fahrenheit { 32.0 } else { 0.0 }
}

/// Conversion factor from `from` to `to` (multiply a value in `from` to get `to`). NaN when
/// the two units cannot be converted.
///
/// Rules: a unit converted to itself is 1 (checked first); percent to any other unit is 0.01;
/// current and voltage give 1 to any target; hardness scales only convert to themselves; the
/// square and cubic inch have no factor except from their metric counterpart.
#[must_use]
pub fn conversion_factor(from: Unit, to: Unit) -> f64 {
    if from == to {
        return 1.0;
    }
    if from == Unit::Percent {
        return 0.01;
    }
    if matches!(from, Unit::Ampere | Unit::Volt) {
        return 1.0;
    }
    if from.quantity() != to.quantity() || from.quantity() == Quantity::Hardness {
        return f64::NAN;
    }
    match (from, to) {
        (Unit::Mm, Unit::In) => return MM_TO_IN,
        (Unit::Deg, Unit::Rad) => return DEG_TO_RAD,
        (Unit::Celsius, Unit::Fahrenheit) => return C_TO_F,
        (Unit::Cm2, Unit::In2) => return CM2_TO_IN2,
        (Unit::Cm3, Unit::In3) => return CM3_TO_IN3,
        _ => {}
    }
    let base = from.quantity().base_unit();
    if to == base {
        return to_base(from);
    }
    to_base(from) / to_base(to)
}

/// Resolves a unit spelling as written in an expression (exact case). Returns `None` for an
/// unknown spelling.
#[must_use]
pub fn to_unit(spelling: &str) -> Option<Unit> {
    use Unit::*;
    if let Some(u) = Unit::ALL
        .iter()
        .copied()
        .find(|u| u.short_name() == spelling)
    {
        return Some(u);
    }
    Some(match spelling {
        "\"" | "inches" => In,
        "\"/min" => InPerMin,
        "kw" => Kw,
        "dps" => DegPerSec,
        "dpm" => DegPerMin,
        "mps" => MPerSec,
        "fps" | "f/s" => FtPerSec,
        "mpm" | "m/m" => MPerMin,
        "fpm" | "f/m" => FtPerMin,
        "lpm" => LPerMin,
        "cfm" => Ft3PerMin,
        "mmpm" | "mm/m" => MmPerMin,
        "mmps" => MmPerSec,
        "cmpm" | "cm/m" => CmPerMin,
        "cmps" => CmPerSec,
        "inpm" | "in/m" => InPerMin,
        "inps" => InPerSec,
        "meters" => M,
        "degrees" => Deg,
        "hours" => Hour,
        "days" => Day,
        "thou" | "mils" => Mil,
        "min" | "minutes" => Minute,
        "seconds" => S,
        "radians" => Rad,
        "percent" => Percent,
        "millimeters" => Mm,
        "milliseconds" => Ms,
        _ => return None,
    })
}

/// True when `c` may start a unit suffix after a number: a letter or the inch mark.
#[must_use]
pub fn starts_unit(c: char) -> bool {
    c.is_alphabetic() || c == '"'
}

/// True when `c` may continue a unit spelling.
#[must_use]
pub fn continues_unit(c: char) -> bool {
    c.is_alphabetic() || matches!(c, '/' | '"' | '\u{b2}' | '\u{b3}' | '%')
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pinned_factors_are_bit_exact() {
        assert_eq!(
            conversion_factor(Unit::In, Unit::Mm).to_bits(),
            25.4f64.to_bits()
        );
        assert_eq!(
            conversion_factor(Unit::Ft, Unit::Mm).to_bits(),
            304.799_999_999_999_95f64.to_bits()
        );
        assert_ne!(conversion_factor(Unit::Ft, Unit::Mm), 304.8);
        assert_eq!(
            conversion_factor(Unit::Mm, Unit::In),
            0.039_370_078_740_157_48
        );
        assert_eq!(
            conversion_factor(Unit::Rad, Unit::Deg),
            57.295_779_513_082_32
        );
        assert_eq!(
            conversion_factor(Unit::Deg, Unit::Rad),
            0.017_453_292_519_943_295
        );
        assert_eq!(conversion_factor(Unit::Lb, Unit::Kg), 0.453_592_37);
        assert_eq!(conversion_factor(Unit::Hp, Unit::W), 745.699_872);
        assert_eq!(
            conversion_factor(Unit::Fahrenheit, Unit::Celsius),
            0.555_556
        );
        assert_eq!(conversion_offset(Unit::Fahrenheit), 32.0);
        assert_eq!(conversion_factor(Unit::Celsius, Unit::Fahrenheit), 1.8);
        assert_eq!(
            conversion_factor(Unit::Psi, Unit::Bar),
            0.068_947_572_931_783_07
        );
        assert_eq!(
            conversion_factor(Unit::FtLb, Unit::Nm),
            1.355_817_947_002_838_9
        );
        assert_eq!(
            conversion_factor(Unit::Ft3PerMin, Unit::LPerMin),
            28.316_846_591_999_987
        );
    }

    #[test]
    fn factors_to_base() {
        let expect: [(Unit, f64); 14] = [
            (Unit::Rph, 0.016_666_666_666_666_666),
            (Unit::DegPerMin, 0.002_777_777_777_777_778),
            (Unit::DegPerSec, 0.166_666_666_666_666_66),
            (Unit::InPerSec, 1524.0),
            (Unit::FtPerMin, 304.799_999_999_999_95),
            (Unit::FtPerSec, 18_287.999_999_999_996),
            (Unit::Mil, 0.0254),
            (Unit::Yd, 914.4),
            (Unit::Oz, 0.028_349_523_125),
            (Unit::Minute, 60.0),
            (Unit::Day, 86_400.0),
            (Unit::Mg, 1e-6),
            (Unit::Kw, 1000.0),
            (Unit::CmPerSec, 600.0),
        ];
        for (u, f) in expect {
            let base = u.quantity().base_unit();
            assert_eq!(conversion_factor(u, base).to_bits(), f.to_bits(), "{u:?}");
        }
    }

    #[test]
    fn special_pairs() {
        assert!(conversion_factor(Unit::In2, Unit::Cm2).is_nan());
        assert!(conversion_factor(Unit::In3, Unit::Cm3).is_nan());
        assert_eq!(conversion_factor(Unit::Cm2, Unit::In2), 0.155_003);
        assert_eq!(conversion_factor(Unit::Cm3, Unit::In3), 0.061_023_7);
        assert_eq!(conversion_factor(Unit::Percent, Unit::Mm), 0.01);
        assert_eq!(conversion_factor(Unit::Ampere, Unit::Kg), 1.0);
        assert_eq!(conversion_factor(Unit::Volt, Unit::Mm), 1.0);
        assert!(conversion_factor(Unit::Hrc, Unit::Hra).is_nan());
        assert_eq!(conversion_factor(Unit::Hrc, Unit::Hrc), 1.0);
        assert!(conversion_factor(Unit::Mm, Unit::Kg).is_nan());
    }

    #[test]
    fn spellings() {
        assert_eq!(to_unit("mm"), Some(Unit::Mm));
        assert_eq!(to_unit("\""), Some(Unit::In));
        assert_eq!(to_unit("\"/min"), Some(Unit::InPerMin));
        assert_eq!(to_unit("percent"), Some(Unit::Percent));
        assert_eq!(to_unit("M"), Some(Unit::Minute));
        assert_eq!(to_unit("MM"), None);
        assert_eq!(to_unit("cfm"), Some(Unit::Ft3PerMin));
        assert_eq!(to_unit("min"), Some(Unit::Minute));
        for missing in ["um", "mm\u{b2}", "mm\u{b3}", "sec", "hr", "lbs", "Mm"] {
            assert_eq!(to_unit(missing), None, "{missing}");
        }
        assert_eq!(Unit::from_id(60), Some(Unit::Hv));
        assert_eq!(Unit::ALL.len(), 60);
        for (i, u) in Unit::ALL.iter().enumerate() {
            assert_eq!(u.id() as usize, i + 1);
        }
    }
}

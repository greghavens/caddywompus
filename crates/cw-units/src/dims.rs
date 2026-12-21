//! Dimension vectors of the parameter unit system.

/// Exponents of the base quantities of the parameter unit system.
///
/// Besides the seven physical base quantities, plane angle, solid angle, currency, percentage
/// and pieces are kept as independent dimensions, so for example an angle is never
/// dimensionally equivalent to a plain number or to a length.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
///
/// Exponents are `i32`, so the sum over every factor of a complex unit is exact (no
/// saturation can make two different units compare equal).
pub struct Dimensions(pub [i32; Dimensions::COUNT]);

impl Dimensions {
    /// Number of base quantities.
    pub const COUNT: usize = 12;
    /// Index of length.
    pub const LENGTH: usize = 0;
    /// Index of mass.
    pub const MASS: usize = 1;
    /// Index of time.
    pub const TIME: usize = 2;
    /// Index of plane angle.
    pub const ANGLE: usize = 3;
    /// Index of temperature.
    pub const TEMPERATURE: usize = 4;
    /// Index of electric current.
    pub const CURRENT: usize = 5;
    /// Index of amount of substance.
    pub const AMOUNT: usize = 6;
    /// Index of luminous intensity.
    pub const LUMINOUS_INTENSITY: usize = 7;
    /// Index of solid angle.
    pub const SOLID_ANGLE: usize = 8;
    /// Index of currency.
    pub const CURRENCY: usize = 9;
    /// Index of percentage.
    pub const PERCENTAGE: usize = 10;
    /// Index of pieces (count).
    pub const PIECES: usize = 11;

    /// No dimension (a plain number).
    pub const NONE: Self = Self([0; Self::COUNT]);

    /// Builds a vector from `(index, exponent)` pairs.
    #[must_use]
    pub const fn from_pairs(pairs: &[(usize, i32)]) -> Self {
        let mut d = [0i32; Self::COUNT];
        let mut i = 0;
        while i < pairs.len() {
            d[pairs[i].0] = pairs[i].1;
            i += 1;
        }
        Self(d)
    }

    /// `self + other * power`, saturating (saturation needs exponents far beyond any unit).
    #[inline]
    #[must_use]
    pub const fn add_scaled(self, other: Self, power: i8) -> Self {
        let mut d = self.0;
        let mut i = 0;
        while i < Self::COUNT {
            d[i] = d[i].saturating_add(other.0[i].saturating_mul(power as i32));
            i += 1;
        }
        Self(d)
    }

    /// Whether every exponent is zero.
    #[inline]
    #[must_use]
    pub const fn is_none(&self) -> bool {
        let mut i = 0;
        while i < Self::COUNT {
            if self.0[i] != 0 {
                return false;
            }
            i += 1;
        }
        true
    }

    /// Whether this is exactly the dimension of a plane angle.
    #[inline]
    #[must_use]
    pub fn is_angle(&self) -> bool {
        *self == Quantity::Angle.dimensions()
    }

    /// Whether this is exactly the dimension of a length.
    #[inline]
    #[must_use]
    pub fn is_length(&self) -> bool {
        *self == Quantity::Length.dimensions()
    }
}

/// The quantity (unit family) a simple unit measures.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Quantity {
    /// Length.
    Length,
    /// Mass.
    Mass,
    /// Time.
    Time,
    /// Angle.
    Angle,
    /// Temperature.
    Temperature,
    /// Current.
    Current,
    /// Substance.
    Substance,
    /// Luminosity.
    Luminosity,
    /// Currency.
    Currency,
    /// Percentage.
    Percentage,
    /// Pieces.
    Pieces,
    /// Area.
    Area,
    /// Volume.
    Volume,
    /// Speed.
    Speed,
    /// Angular velocity.
    AngularVelocity,
    /// Flow rate.
    FlowRate,
    /// Force.
    Force,
    /// Pressure.
    Pressure,
    /// Energy.
    Energy,
    /// Power.
    Power,
    /// Viscosity.
    Viscosity,
    /// Frequency.
    Frequency,
    /// Charge.
    Charge,
    /// Capacitance.
    Capacitance,
    /// Conductance.
    Conductance,
    /// Resistance.
    Resistance,
    /// Electromotive force.
    ElectromotiveForce,
    /// Inductance.
    Inductance,
    /// Magnetic flux.
    MagneticFlux,
    /// Magnetic field.
    MagneticField,
    /// Magnetizing field.
    MagnetizingField,
    /// Luminous flux.
    LuminousFlux,
    /// Illuminance.
    Illuminance,
    /// Solid angle.
    SolidAngle,
}

impl Quantity {
    /// The dimension vector of the quantity.
    #[must_use]
    pub const fn dimensions(self) -> Dimensions {
        use Dimensions as D;
        const L: usize = D::LENGTH;
        const M: usize = D::MASS;
        const T: usize = D::TIME;
        const I: usize = D::CURRENT;
        const J: usize = D::LUMINOUS_INTENSITY;
        match self {
            Quantity::Length => D::from_pairs(&[(L, 1)]),
            Quantity::Mass => D::from_pairs(&[(M, 1)]),
            Quantity::Time => D::from_pairs(&[(T, 1)]),
            Quantity::Angle => D::from_pairs(&[(D::ANGLE, 1)]),
            Quantity::Temperature => D::from_pairs(&[(D::TEMPERATURE, 1)]),
            Quantity::Current => D::from_pairs(&[(I, 1)]),
            Quantity::Substance => D::from_pairs(&[(D::AMOUNT, 1)]),
            Quantity::Luminosity => D::from_pairs(&[(J, 1)]),
            Quantity::Currency => D::from_pairs(&[(D::CURRENCY, 1)]),
            Quantity::Percentage => D::from_pairs(&[(D::PERCENTAGE, 1)]),
            Quantity::Pieces => D::from_pairs(&[(D::PIECES, 1)]),
            Quantity::Area => D::from_pairs(&[(L, 2)]),
            Quantity::Volume => D::from_pairs(&[(L, 3)]),
            Quantity::Speed => D::from_pairs(&[(L, 1), (T, -1)]),
            Quantity::AngularVelocity => D::from_pairs(&[(D::ANGLE, 1), (T, -1)]),
            Quantity::FlowRate => D::from_pairs(&[(L, 3), (T, -1)]),
            Quantity::Force => D::from_pairs(&[(M, 1), (L, 1), (T, -2)]),
            Quantity::Pressure => D::from_pairs(&[(M, 1), (L, -1), (T, -2)]),
            Quantity::Energy => D::from_pairs(&[(M, 1), (L, 2), (T, -2)]),
            Quantity::Power => D::from_pairs(&[(M, 1), (L, 2), (T, -3)]),
            Quantity::Viscosity => D::from_pairs(&[(M, 1), (L, -1), (T, -1)]),
            Quantity::Frequency => D::from_pairs(&[(T, -1)]),
            Quantity::Charge => D::from_pairs(&[(I, 1), (T, 1)]),
            Quantity::Capacitance => D::from_pairs(&[(M, -1), (L, -2), (T, 4), (I, 2)]),
            Quantity::Conductance => D::from_pairs(&[(M, -1), (L, -2), (T, 3), (I, 2)]),
            Quantity::Resistance => D::from_pairs(&[(M, 1), (L, 2), (T, -3), (I, -2)]),
            Quantity::ElectromotiveForce => D::from_pairs(&[(M, 1), (L, 2), (T, -3), (I, -1)]),
            Quantity::Inductance => D::from_pairs(&[(M, 1), (L, 2), (T, -2), (I, -2)]),
            Quantity::MagneticFlux => D::from_pairs(&[(M, 1), (L, 2), (T, -2), (I, -1)]),
            Quantity::MagneticField => D::from_pairs(&[(M, 1), (T, -2), (I, -1)]),
            Quantity::MagnetizingField => D::from_pairs(&[(I, 1), (L, -1)]),
            Quantity::LuminousFlux => D::from_pairs(&[(J, 1), (D::SOLID_ANGLE, 1)]),
            Quantity::Illuminance => D::from_pairs(&[(J, 1), (D::SOLID_ANGLE, 1), (L, -2)]),
            Quantity::SolidAngle => D::from_pairs(&[(D::SOLID_ANGLE, 1)]),
        }
    }
}

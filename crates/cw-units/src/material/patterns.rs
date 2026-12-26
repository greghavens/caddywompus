//! The feet-inch and degree-minute-second symbol patterns of the catalog.

/// The known symbol patterns.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Pattern {
    /// `x′x″`: major′minor″ with a decimal minor part.
    PrimeDouble,
    /// `x′–x″`.
    PrimeDashDouble,
    /// `x′x x/2″`: major′whole fraction″.
    PrimeFraction,
    /// `x′–x x/2″`.
    PrimeDashFraction,
    /// `x x/2″`: whole fraction″ (no major part).
    Fraction,
    /// `x-x/2″`.
    DashFraction,
    /// `x°x′x″`.
    DegreeMinuteSecond,
    /// `N x°x′x″ E`: surveyor bearing.
    Bearing,
    /// `xdx′x″`.
    DegreeLetter,
}

impl Pattern {
    pub(crate) fn from_text(s: &str) -> Option<Self> {
        Some(match s {
            "x′x″" => Self::PrimeDouble,
            "x′–x″" => Self::PrimeDashDouble,
            "x′x x/2″" => Self::PrimeFraction,
            "x′–x x/2″" => Self::PrimeDashFraction,
            "x x/2″" => Self::Fraction,
            "x-x/2″" => Self::DashFraction,
            "x°x′x″" => Self::DegreeMinuteSecond,
            "N x°x′x″ E" => Self::Bearing,
            "xdx′x″" => Self::DegreeLetter,
            _ => return None,
        })
    }
}

/// How many minor units make one major unit for a pattern on a given unit: 12 inches per foot
/// for an inch value, 60 for minute/second and degree/minute splits.
#[inline]
pub(crate) const fn minor_per_major(unit_is_inch: bool) -> f64 {
    if unit_is_inch { 12.0 } else { 60.0 }
}

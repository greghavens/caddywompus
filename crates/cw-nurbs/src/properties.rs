//! Surface direction property flags.

use std::ops::{BitOr, BitOrAssign};

/// Fusion's `NurbsSurfaceProperties` bit flags for one surface direction (U or V).
///
/// The value is an OR of the flags, for example `OPEN | RATIONAL` = 9.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub struct NurbsSurfaceProperties(u32);

impl NurbsSurfaceProperties {
    /// No flags.
    pub const NONE: Self = Self(0);
    /// Open in this direction (`0x01`).
    pub const OPEN: Self = Self(0x01);
    /// Closed in this direction (`0x02`).
    pub const CLOSED: Self = Self(0x02);
    /// Periodic in this direction (`0x04`).
    pub const PERIODIC: Self = Self(0x04);
    /// Rational (`0x08`).
    pub const RATIONAL: Self = Self(0x08);

    /// Flags from raw bits (unknown bits are kept, so validation can reject them).
    #[inline]
    #[must_use]
    pub const fn from_bits(bits: u32) -> Self {
        Self(bits)
    }

    /// Raw bits.
    #[inline]
    #[must_use]
    pub const fn bits(self) -> u32 {
        self.0
    }

    /// True when every flag of `other` is set in `self`.
    #[inline]
    #[must_use]
    pub const fn contains(self, other: Self) -> bool {
        self.0 & other.0 == other.0
    }
}

impl BitOr for NurbsSurfaceProperties {
    type Output = Self;
    #[inline]
    fn bitor(self, o: Self) -> Self {
        Self(self.0 | o.0)
    }
}

impl BitOrAssign for NurbsSurfaceProperties {
    #[inline]
    fn bitor_assign(&mut self, o: Self) {
        self.0 |= o.0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn flags() {
        let p = NurbsSurfaceProperties::OPEN | NurbsSurfaceProperties::RATIONAL;
        assert_eq!(p.bits(), 9);
        assert!(p.contains(NurbsSurfaceProperties::OPEN));
        assert!(!p.contains(NurbsSurfaceProperties::CLOSED));
    }
}

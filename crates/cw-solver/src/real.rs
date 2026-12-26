//! The scalar type the constraint equations are written over.
//!
//! The solver's Jacobian holds the exact derivatives of the constraint equations. Rather
//! than differentiating every equation by hand, the equations are written once over the
//! [`Real`] trait and evaluated either over plain `f64` (values) or over [`Dual`] numbers
//! (forward-mode differentiation: one Jacobian column per pass, seeded on one unknown).
//! The derivatives are exact up to floating-point rounding, with no step size.

use std::ops::{Add, Div, Mul, Neg, Sub};

/// A scalar the constraint equations can be evaluated over.
pub trait Real:
    Copy
    + std::fmt::Debug
    + Add<Output = Self>
    + Sub<Output = Self>
    + Mul<Output = Self>
    + Div<Output = Self>
    + Neg<Output = Self>
    + Add<f64, Output = Self>
    + Sub<f64, Output = Self>
    + Mul<f64, Output = Self>
    + Div<f64, Output = Self>
{
    /// A constant.
    fn c(v: f64) -> Self;
    /// A value with derivative `d` along the seeded direction (plain values drop `d`).
    fn dual(v: f64, d: f64) -> Self;
    /// The value (the derivative part dropped).
    fn v(self) -> f64;
    fn sqrt(self) -> Self;
    fn sin(self) -> Self;
    fn cos(self) -> Self;
    /// `atan2(self, x)`.
    fn atan2(self, x: Self) -> Self;
    fn acos(self) -> Self;

    /// Absolute value; the derivative at zero is taken as zero.
    #[must_use]
    fn abs(self) -> Self {
        if self.v() < 0.0 {
            -self
        } else if self.v() > 0.0 {
            self
        } else {
            self * 0.0
        }
    }

    /// `sqrt(self² + o²)`; the derivative at the origin is taken as zero.
    #[must_use]
    fn hypot(self, o: Self) -> Self {
        let h = self.v().hypot(o.v());
        if h == 0.0 {
            return self * 0.0;
        }
        (self * self + o * o).sqrt()
    }
}

impl Real for f64 {
    fn c(v: f64) -> Self {
        v
    }
    fn dual(v: f64, _d: f64) -> Self {
        v
    }
    fn v(self) -> f64 {
        self
    }
    fn sqrt(self) -> Self {
        f64::sqrt(self)
    }
    fn sin(self) -> Self {
        f64::sin(self)
    }
    fn cos(self) -> Self {
        f64::cos(self)
    }
    fn atan2(self, x: Self) -> Self {
        f64::atan2(self, x)
    }
    fn acos(self) -> Self {
        f64::acos(self)
    }
    fn abs(self) -> Self {
        f64::abs(self)
    }
    fn hypot(self, o: Self) -> Self {
        // The plain square root of the sum of squares, not the library hypot.
        (o * o + self * self).sqrt()
    }
}

/// A forward-mode dual number: a value and its derivative along one seeded direction.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Dual {
    pub v: f64,
    pub d: f64,
}

impl Dual {
    /// The seeded unknown: value `v`, derivative 1.
    #[must_use]
    pub fn var(v: f64) -> Self {
        Self { v, d: 1.0 }
    }
}

impl Add for Dual {
    type Output = Self;
    fn add(self, o: Self) -> Self {
        Self {
            v: self.v + o.v,
            d: self.d + o.d,
        }
    }
}

impl Sub for Dual {
    type Output = Self;
    fn sub(self, o: Self) -> Self {
        Self {
            v: self.v - o.v,
            d: self.d - o.d,
        }
    }
}

impl Mul for Dual {
    type Output = Self;
    fn mul(self, o: Self) -> Self {
        Self {
            v: self.v * o.v,
            d: self.d * o.v + self.v * o.d,
        }
    }
}

impl Div for Dual {
    type Output = Self;
    fn div(self, o: Self) -> Self {
        Self {
            v: self.v / o.v,
            d: (self.d * o.v - self.v * o.d) / (o.v * o.v),
        }
    }
}

impl Neg for Dual {
    type Output = Self;
    fn neg(self) -> Self {
        Self {
            v: -self.v,
            d: -self.d,
        }
    }
}

impl Add<f64> for Dual {
    type Output = Self;
    fn add(self, o: f64) -> Self {
        Self {
            v: self.v + o,
            d: self.d,
        }
    }
}

impl Sub<f64> for Dual {
    type Output = Self;
    fn sub(self, o: f64) -> Self {
        Self {
            v: self.v - o,
            d: self.d,
        }
    }
}

impl Mul<f64> for Dual {
    type Output = Self;
    fn mul(self, o: f64) -> Self {
        Self {
            v: self.v * o,
            d: self.d * o,
        }
    }
}

impl Div<f64> for Dual {
    type Output = Self;
    fn div(self, o: f64) -> Self {
        Self {
            v: self.v / o,
            d: self.d / o,
        }
    }
}

impl Real for Dual {
    fn c(v: f64) -> Self {
        Self { v, d: 0.0 }
    }
    fn dual(v: f64, d: f64) -> Self {
        Self { v, d }
    }
    fn v(self) -> f64 {
        self.v
    }
    fn sqrt(self) -> Self {
        let s = self.v.sqrt();
        Self {
            v: s,
            d: if s == 0.0 { 0.0 } else { self.d / (2.0 * s) },
        }
    }
    fn sin(self) -> Self {
        Self {
            v: self.v.sin(),
            d: self.d * self.v.cos(),
        }
    }
    fn cos(self) -> Self {
        Self {
            v: self.v.cos(),
            d: -self.d * self.v.sin(),
        }
    }
    fn atan2(self, x: Self) -> Self {
        let den = self.v * self.v + x.v * x.v;
        Self {
            v: self.v.atan2(x.v),
            d: if den == 0.0 {
                0.0
            } else {
                (x.v * self.d - self.v * x.d) / den
            },
        }
    }
    fn acos(self) -> Self {
        let s = (1.0 - self.v * self.v).sqrt();
        Self {
            v: self.v.acos(),
            d: if s == 0.0 { 0.0 } else { -self.d / s },
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The derivative of `f` at `x` by forward-mode differentiation.
    fn deriv(f: impl Fn(Dual) -> Dual, x: f64) -> f64 {
        f(Dual::var(x)).d
    }

    #[test]
    fn dual_derivatives_are_exact() {
        // d/dx (x² sin x) = 2x sin x + x² cos x
        let x = 0.7_f64;
        let d = deriv(|t| t * t * t.sin(), x);
        assert!((d - (2.0 * x * x.sin() + x * x * x.cos())).abs() < 1e-15);
        // d/dx sqrt(x² + 9) at 4 = 4/5
        assert!((deriv(|t| t.hypot(Dual::c(3.0)), 4.0) - 0.8).abs() < 1e-15);
        // d/dx atan2(x, 1) = 1 / (1 + x²)
        assert!((deriv(|t| t.atan2(Dual::c(1.0)), 2.0) - 0.2).abs() < 1e-15);
        // d/dx 1/x = -1/x²
        assert!((deriv(|t| Dual::c(1.0) / t, 2.0) + 0.25).abs() < 1e-15);
        // d/dx acos(x) at 0.6 = -1/0.8
        assert!((deriv(Real::acos, 0.6) + 1.25).abs() < 1e-14);
    }

    #[test]
    fn kinks_take_a_zero_derivative() {
        assert_eq!(deriv(Real::abs, 0.0), 0.0);
        assert_eq!(deriv(|t| t.hypot(Dual::c(0.0)), 0.0), 0.0);
        assert_eq!(deriv(Real::sqrt, 0.0), 0.0);
        assert_eq!(deriv(Real::abs, -2.0), -1.0);
    }

    #[test]
    fn f64_and_dual_agree_on_values() {
        let f = |t: f64| (t * t + 1.0).sqrt().atan2(t.cos());
        let g = |t: Dual| (t * t + 1.0).sqrt().atan2(t.cos());
        for x in [-2.0, 0.0, 0.3, 5.0] {
            assert_eq!(f(x), g(Dual::var(x)).v);
        }
    }
}

//! A point on a kernel curve with its derivatives, evaluated on demand.
//!
//! The root finder asks a curve point for its position, derivatives, unit tangent and
//! curvature many times; the point evaluates the curve once for as many derivatives as have
//! been asked for so far (at most five) and keeps them.
//!
//! - **Unit vectors** are the vector divided by its length when the squared length,
//!   `x² + y² + z²`, is at least `1e-20`, and the zero vector otherwise.
//! - **Tangent:** the unit first derivative. Where the first derivative vanishes, the unit
//!   second derivative, negated when looking from below; a point with no side looks from below
//!   when it lies above the middle of the curve's range.
//! - **Curvature:** `((P′ × P″) × P′) / |P′|⁴`, each component formed from the cross product's
//!   components as written below, and zero when `|P′|²` is below `1e-11`.

use super::curve::{CurveDerivs, KernelCurve};

/// The smallest squared length a vector can be scaled to unit length from.
const UNIT_LENGTH_SQ_MIN: f64 = 1e-20;
/// The kernel's machine resolution.
pub(crate) const RESMCH: f64 = 1e-11;
/// The most derivatives a curve point evaluates.
const MAX_DERIVS: usize = 5;

/// `x² + y² + z²` in that order.
pub(crate) fn len_sq(a: [f64; 3]) -> f64 {
    a[0] * a[0] + a[1] * a[1] + a[2] * a[2]
}

/// The kernel's unit vector of `a`.
pub(crate) fn normalise(a: [f64; 3]) -> [f64; 3] {
    let l2 = len_sq(a);
    if l2 >= UNIT_LENGTH_SQ_MIN {
        let l = l2.sqrt();
        [a[0] / l, a[1] / l, a[2] / l]
    } else {
        [0.0; 3]
    }
}

/// A point on a kernel curve.
#[derive(Clone, Debug)]
pub(crate) struct Cvec<'a> {
    pub curve: &'a KernelCurve,
    /// The parameter.
    pub t: f64,
    /// The side the curve is looked at from: `1` above, `-1` below, `0` neither.
    pub side: i8,
    /// The curve's parameter range, for choosing a side when there is none.
    pub range: (f64, f64),
    data: Option<CurveDerivs>,
}

impl<'a> Cvec<'a> {
    pub(crate) fn new(curve: &'a KernelCurve, t: f64, side: i8, range: (f64, f64)) -> Self {
        Self {
            curve,
            t,
            side,
            range,
            data: None,
        }
    }

    /// Moves the point to `t` on the same side, dropping what was evaluated.
    pub(crate) fn overwrite(&mut self, t: f64, side: i8) {
        self.t = t;
        self.side = side;
        self.data = None;
    }

    /// The number of derivatives evaluated so far, `None` before the first evaluation.
    pub(crate) fn evaluated(&self) -> Option<usize> {
        self.data.as_ref().map(|d| d.derivs.len())
    }

    /// Makes sure at least `n` derivatives (at most five) have been evaluated; returns how
    /// many there are, `None` when the curve cannot be evaluated.
    pub(crate) fn prepare(&mut self, n: usize) -> Option<usize> {
        let n = n.min(MAX_DERIVS);
        if self.evaluated().is_none_or(|have| have < n) {
            self.data = Some(self.curve.evaluate(self.t, n, self.side)?);
        }
        self.evaluated()
    }

    /// The position.
    pub(crate) fn p(&mut self) -> [f64; 3] {
        self.prepare(0);
        self.data.as_ref().map_or([0.0; 3], |d| d.point)
    }

    /// The `k`-th derivative (`k ≥ 1`), zero when it cannot be evaluated.
    pub(crate) fn d(&mut self, k: usize) -> [f64; 3] {
        self.prepare(k);
        self.data
            .as_ref()
            .and_then(|d| d.derivs.get(k - 1).copied())
            .unwrap_or([0.0; 3])
    }

    /// The unit tangent.
    pub(crate) fn tangent(&mut self) -> [f64; 3] {
        let t1 = normalise(self.d(1));
        if t1 != [0.0; 3] {
            return t1;
        }
        let d2 = self.d(2);
        let side = if self.side == 0 {
            let mid = 0.5 * (self.range.0 + self.range.1);
            if mid < self.t { -1 } else { 1 }
        } else {
            self.side
        };
        if side == -1 {
            normalise([-d2[0], -d2[1], -d2[2]])
        } else {
            normalise(d2)
        }
    }

    /// The curvature vector.
    pub(crate) fn curvature(&mut self) -> [f64; 3] {
        if self.prepare(2).is_none_or(|n| n < 2) {
            return [0.0; 3];
        }
        let p1 = self.d(1);
        let l2 = len_sq(p1);
        if l2 < RESMCH {
            return [0.0; 3];
        }
        let p2 = self.d(2);
        let (x, y, z) = (p1[0], p1[1], p1[2]);
        let cx = y * p2[2] - z * p2[1];
        let cy = z * p2[0] - x * p2[2];
        let cz = x * p2[1] - y * p2[0];
        let d4 = l2 * l2;
        [
            (cy * z - cz * y) / d4,
            (cz * x - cx * z) / d4,
            (cx * y - cy * x) / d4,
        ]
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_math::{Point3, Vector3};

    fn circle() -> KernelCurve {
        KernelCurve::Ellipse {
            centre: Point3::new(0.0, 0.0, 0.0),
            normal: Vector3::new(0.0, 0.0, 1.0),
            major: Vector3::new(2.0, 0.0, 0.0),
            ratio: 1.0,
        }
    }

    #[test]
    fn circle_tangent_and_curvature() {
        let c = circle();
        let mut v = Cvec::new(&c, 0.0, 0, (-std::f64::consts::PI, std::f64::consts::PI));
        assert_eq!(v.p(), [2.0, 0.0, 0.0]);
        assert_eq!(v.tangent(), [0.0, 1.0, 0.0]);
        let k = v.curvature();
        assert!((k[0] + 0.5).abs() < 1e-15 && k[1].abs() < 1e-15 && k[2] == 0.0);
        assert_eq!(v.evaluated(), Some(2));
    }

    #[test]
    fn stopped_line_takes_its_tangent_from_the_second_derivative() {
        let l = KernelCurve::Straight {
            root: Point3::new(0.0, 0.0, 0.0),
            direction: Vector3::new(1.0, 0.0, 0.0),
            scale: 0.0,
        };
        let mut v = Cvec::new(&l, 0.5, -1, (0.0, 1.0));
        assert_eq!(v.tangent(), [0.0; 3]);
        assert_eq!(v.curvature(), [0.0; 3]);
    }

    #[test]
    fn unit_vectors_need_a_squared_length_of_1e_20() {
        assert_eq!(normalise([1e-10, 0.0, 0.0]), [1.0, 0.0, 0.0]);
        assert_eq!(normalise([9e-11, 0.0, 0.0]), [0.0; 3]);
    }
}

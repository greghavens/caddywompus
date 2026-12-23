//! The kernel's base for functions along a curve: the curve, the parameter range searched,
//! and the tests its root searches share.

use super::curve::KernelCurve;
use super::cvec::{Cvec, NULL_VALUE, RESABS};
use super::fval::Fval;
use super::interval::Interval;

/// The kernel's evaluation side codes, as the root finder passes them.
const SIDE_LEFT: i32 = 0x4c;
const SIDE_RIGHT: i32 = 0x52;

/// A function along a curve.
#[derive(Clone, Debug)]
pub(crate) struct CurveFunction<'a> {
    pub curve: &'a KernelCurve,
    /// The parameter range searched.
    pub range: Interval,
    /// Whether the function runs along the curve against its parameter.
    pub reversed: bool,
    /// The curve point tolerance, the kernel's absolute resolution unless the function sets
    /// its own.
    pub local_resabs: f64,
    turning: Option<f64>,
    periodic: Option<bool>,
}

#[allow(clippy::neg_cmp_op_on_partial_ord)]
impl<'a> CurveFunction<'a> {
    /// The function along `curve` over `range`; an empty `range` stands for the curve's own
    /// range inside the cube `±10·resabs/resnor` about the origin.
    pub(crate) fn new(curve: &'a KernelCurve, range: Interval) -> Self {
        let bc = super::bounded::BoundedCurve::new(curve, range);
        Self {
            curve,
            range: bc.range,
            reversed: false,
            local_resabs: RESABS,
            turning: None,
            periodic: None,
        }
    }

    /// The curve parameter and evaluation side for the function's parameter `t` and the
    /// root finder's side code.
    pub(crate) fn curve_param(&self, t: f64, side: i32) -> (f64, i8) {
        let s: i8 = match side {
            SIDE_LEFT => -1,
            SIDE_RIGHT => 1,
            _ => 0,
        };
        if self.reversed { (-t, -s) } else { (t, s) }
    }

    /// The curve point for the sample `v`.
    pub(crate) fn cvec(&self, v: &Fval) -> Cvec<'a> {
        let t = if self.reversed { -v.t } else { v.t };
        Cvec::new(self.curve, t, v.side)
    }

    /// The kernel's test that two samples are the same: within `1e-11` in parameter, or
    /// within a parameter step of at most 1 over which the first point's speed moves less
    /// than the point tolerance and the two points lie within it.
    pub(crate) fn fvals_equal(&self, a: &Fval, b: &Fval) -> bool {
        let dt = b.t - a.t;
        if dt < 1e-11 {
            return true;
        }
        if dt > 1.0 {
            return false;
        }
        let lr = self.local_resabs;
        let mut ca = self.cvec(a);
        let d = ca.d(1);
        let (dx, dy, dz) = (d[0], d[1], d[2]);
        if !(dt * dy * dt * dy + dt * dx * dt * dx + dt * dz * dt * dz <= lr * lr) {
            return false;
        }
        let mut cb = self.cvec(b);
        let (pa, pb) = (ca.p(), cb.p());
        let ex = pa[0] - pb[0];
        if !(ex <= lr && -lr <= ex) {
            return false;
        }
        let ey = pa[1] - pb[1];
        if !(ey <= lr && -lr <= ey) {
            return false;
        }
        let ez = pa[2] - pb[2];
        ez <= lr && -lr <= ez && ey * ey + ex * ex + ez * ez <= lr * lr
    }

    /// The kernel's test that the sample `v` and the parameter `t`, a step `dt` away, are the
    /// same: within `1e-11`, or within a step of at most 1 over which the point moves, to
    /// first and to second order, less than the point tolerance.
    pub(crate) fn fval_equals_param(&self, v: &Fval, dt: f64) -> bool {
        if dt < 1e-11 {
            return true;
        }
        if dt > 1.0 {
            return false;
        }
        let lr = self.local_resabs;
        let mut c = self.cvec(v);
        let d = c.d(1);
        if !(dt * d[1] * dt * d[1] + dt * d[0] * dt * d[0] + dt * d[2] * dt * d[2] <= lr * lr) {
            return false;
        }
        let e = c.d(2);
        let h = dt * 0.5 * dt;
        h * e[1] * h * e[1] + h * e[0] * h * e[0] + h * e[2] * h * e[2] <= lr * lr
    }

    /// Whether the range searched is one whole period of a periodic curve.
    pub(crate) fn periodic(&mut self) -> bool {
        if let Some(p) = self.periodic {
            return p;
        }
        let p = self.curve.periodic()
            && (self.range.length() - self.curve.param_period()).abs() <= RESABS;
        self.periodic = Some(p);
        p
    }

    /// Whether the range searched closes on itself.
    pub(crate) fn closed(&mut self) -> bool {
        if self.periodic() {
            return true;
        }
        self.curve.closed()
            && !self.curve.periodic()
            && (self.curve.param_range().length() - self.range.length()).abs() <= RESABS
    }

    /// The function's period: the curve's, when the range searched is a whole period.
    pub(crate) fn period(&mut self) -> f64 {
        if self.periodic() {
            self.curve.param_period()
        } else {
            NULL_VALUE
        }
    }

    /// How far the curve's direction turns over the range searched: none for a straight, the
    /// range's length for an ellipse.
    pub(crate) fn turning_angle(&mut self) -> f64 {
        if let Some(a) = self.turning {
            return a;
        }
        let a = match self.curve {
            KernelCurve::Straight { .. } => 0.0,
            KernelCurve::Ellipse { .. } => self.range.length(),
            KernelCurve::Spline { .. } => super::spline_curve::turning_angle(self.curve, &{
                if self.reversed {
                    self.range.negated()
                } else {
                    self.range
                }
            }),
        };
        self.turning = Some(a);
        a
    }

    /// Whether `[lo, hi]` (`hi` absent for the whole range) is short enough, or the curve
    /// straight enough over the range, for the root search to treat it in one piece.
    pub(crate) fn safe_interval(&mut self, lo: &Fval, hi: Option<&Fval>) -> bool {
        let whole = match hi {
            None => true,
            Some(h) => self.range.length() * 0.5 <= h.t - lo.t,
        };
        !(whole && self.turning_angle() >= std::f64::consts::PI)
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
            major: Vector3::new(1.0, 0.0, 0.0),
            ratio: 1.0,
            subset: Interval::unbounded(),
        }
    }

    #[test]
    fn a_whole_circle_is_periodic_and_turns_a_full_turn() {
        let c = circle();
        let mut f = CurveFunction::new(&c, Interval::empty_interval());
        assert!(f.periodic() && f.closed());
        assert_eq!(f.period(), std::f64::consts::TAU);
        assert_eq!(f.turning_angle(), std::f64::consts::TAU);
        let lo = Fval::new(-1.0, 0.0, 0.0, 0.0, 0);
        assert!(!f.safe_interval(&lo, None));
        // A short piece is safe whatever the curve does over the whole range.
        let hi = Fval::new(-0.5, 0.0, 0.0, 0.0, 0);
        assert!(f.safe_interval(&lo, Some(&hi)));
    }

    #[test]
    fn samples_are_equal_within_the_point_tolerance() {
        let l = KernelCurve::Straight {
            root: Point3::new(0.0, 0.0, 0.0),
            direction: Vector3::new(1.0, 0.0, 0.0),
            scale: 1.0,
            subset: Interval::unbounded(),
        };
        let f = CurveFunction::new(&l, Interval::new(0.0, 10.0));
        let a = Fval::new(1.0, 0.0, 0.0, 0.0, 0);
        assert!(f.fvals_equal(&a, &Fval::new(1.0 + 5e-12, 0.0, 0.0, 0.0, 0)));
        assert!(f.fvals_equal(&a, &Fval::new(1.0 + 5e-7, 0.0, 0.0, 0.0, 0)));
        assert!(!f.fvals_equal(&a, &Fval::new(1.0 + 2e-6, 0.0, 0.0, 0.0, 0)));
        assert!(f.fval_equals_param(&a, 5e-7));
        assert!(!f.fval_equals_param(&a, 2e-6));
        assert!(!f.fvals_equal(&a, &Fval::new(3.0, 0.0, 0.0, 0.0, 0)));
    }

    #[test]
    fn a_reversed_function_runs_against_the_curve() {
        let c = circle();
        let mut f = CurveFunction::new(&c, Interval::empty_interval());
        f.reversed = true;
        assert_eq!(f.curve_param(0.5, SIDE_LEFT), (-0.5, 1));
        assert_eq!(f.curve_param(0.5, SIDE_RIGHT), (-0.5, -1));
        assert_eq!(f.curve_param(0.5, 0x55), (-0.5, 0));
    }
}

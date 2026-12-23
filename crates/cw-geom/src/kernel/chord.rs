//! The kernel's chords: stretches of a curve that a hull test keeps, trimmed plane by plane.

use super::curve::KernelCurve;
use super::curve_function::{CurveFunction, CurveRoot};
use super::cvec::{Cvec, NULL_VALUE};
use super::function::{Finder, RootFunction};
use super::fval::Fval;
use super::interval::Interval;

/// The kernel's `PLANE_DISTANCE`: the signed distance along a curve from the plane through
/// `origin` with unit normal `normal`.
pub(crate) struct PlaneDistance<'a> {
    pub cf: CurveFunction<'a>,
    pub state: Finder,
    pub origin: [f64; 3],
    pub normal: [f64; 3],
    eps: f64,
}

impl<'a> PlaneDistance<'a> {
    /// The distance from the plane through `origin` with unit normal `normal`, along `curve`
    /// over `range`; the root finder's tolerance is `eps`.
    pub(crate) fn new(
        curve: &'a KernelCurve,
        range: Interval,
        eps: f64,
        origin: [f64; 3],
        normal: [f64; 3],
    ) -> Self {
        Self {
            cf: CurveFunction::new(curve, range),
            state: Finder::default(),
            origin,
            normal,
            eps,
        }
    }
}

impl RootFunction for PlaneDistance<'_> {
    fn state(&mut self) -> &mut Finder {
        &mut self.state
    }
    fn epsilon(&self) -> f64 {
        self.eps
    }
    fn fval(&mut self, t: f64, side: i32) -> Option<Fval> {
        let (_, s) = self.cf.curve_param(t, side);
        self.sample_at(t, s)
    }
    fn fvals_equal(&self, a: &Fval, b: &Fval) -> bool {
        self.cf.fvals_equal(a, b)
    }
    fn period(&mut self) -> f64 {
        self.cf.period()
    }
}

impl<'a> CurveRoot<'a> for PlaneDistance<'a> {
    fn curve_fn(&self) -> &CurveFunction<'a> {
        &self.cf
    }

    /// The distance and its first two derivatives:
    /// `((P − O)·N)` summed y, x, z, and `P′·N`, `P″·N` summed y, x, z; null where the curve
    /// gives too few derivatives.
    fn sample(&mut self, c: &mut Cvec<'a>) -> Option<Fval> {
        let (o, n) = (self.origin, self.normal);
        let levels = c.prepare(2);
        let (mut f, mut d1, mut d2) = (NULL_VALUE, NULL_VALUE, NULL_VALUE);
        if let Some(l) = levels {
            let p = c.p();
            f = ((p[1] - o[1]) * n[1] + (p[0] - o[0]) * n[0]) + (p[2] - o[2]) * n[2];
            if l >= 1 {
                let a = c.d(1);
                d1 = (a[1] * n[1] + n[0] * a[0]) + a[2] * n[2];
                if l >= 2 {
                    let b = c.d(2);
                    d2 = (b[1] * n[1] + n[0] * b[0]) + b[2] * n[2];
                }
            }
        }
        let t = if self.cf.reversed { -c.t } else { c.t };
        let mut v = Fval::new(t, f, d1, d2, 0);
        v.side = c.side;
        Some(v)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_math::{Point3, Vector3};

    #[test]
    fn the_distance_from_a_plane_along_a_line() {
        let l = KernelCurve::Straight {
            root: Point3::new(0.0, 0.0, 0.0),
            direction: Vector3::new(1.0, 1.0, 0.0),
            scale: 1.0,
            subset: Interval::unbounded(),
        };
        let mut d = PlaneDistance::new(
            &l,
            Interval::new(0.0, 2.0),
            1e-10,
            [0.5, 0.0, 0.0],
            [1.0, 0.0, 0.0],
        );
        let v = d.fval(1.5, 0).unwrap();
        assert_eq!((v.t, v.f), (1.5, [1.0, 1.0, 0.0]));
    }
}

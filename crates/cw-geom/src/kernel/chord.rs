//! The kernel's chords: stretches of a curve that a hull test keeps, trimmed plane by plane.

use super::curve::KernelCurve;
use super::curve_function::seek;
use super::curve_function::{CurveFunction, CurveRoot};
use super::cvec::RESNOR;
use super::cvec::{Cvec, NULL_VALUE};
use super::function::{Finder, RootFunction};
use super::fval::Fval;
use super::fval::RootType;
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
    fn coincident_region(&mut self, lo: &Fval, hi: &Fval) -> bool {
        super::curve_function::curve_coincident_region(self, lo, hi)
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

/// One stretch of a chord: the curve points at its ends.
#[derive(Clone, Debug)]
pub(crate) struct ChordPiece<'a> {
    pub lo: Cvec<'a>,
    pub hi: Cvec<'a>,
}

/// The kernel's `CHORD`: a list of stretches of one curve. The chord is null when its first
/// stretch starts at the null parameter.
#[derive(Clone, Debug)]
pub(crate) struct Chord<'a> {
    pub curve: &'a KernelCurve,
    pub pieces: Vec<ChordPiece<'a>>,
}

impl<'a> Chord<'a> {
    /// The chord of `curve` between the parameters `lo` and `hi`.
    pub(crate) fn new(curve: &'a KernelCurve, lo: f64, hi: f64) -> Self {
        Self {
            curve,
            pieces: vec![ChordPiece {
                lo: Cvec::new(curve, lo, 0),
                hi: Cvec::new(curve, hi, 0),
            }],
        }
    }

    /// Whether nothing is left of the chord.
    pub(crate) fn is_null(&self) -> bool {
        self.pieces[0].lo.t == NULL_VALUE
    }

    /// The kernel's `CHORD::trim_with_plane`: keeps the parts of each stretch on the inner
    /// side of the plane through `point` with unit outward normal `normal`, moved `tol` along
    /// the normal.
    #[allow(clippy::neg_cmp_op_on_partial_ord)]
    pub(crate) fn trim_with_plane(&mut self, point: [f64; 3], normal: [f64; 3], tol: f64) {
        let first = &self.pieces[0];
        let range = Interval::new(first.lo.t, first.hi.t);
        let origin = [
            tol * normal[0] + point[0],
            tol * normal[1] + point[1],
            tol * normal[2] + point[2],
        ];
        let mut d = PlaneDistance::new(self.curve, range, RESNOR, origin, normal);
        let mut out: Vec<ChordPiece<'a>> = Vec::new();
        for mut piece in std::mem::take(&mut self.pieces) {
            let lo = d
                .sample(&mut piece.lo.clone())
                .expect("plane distance sample");
            let hi = d
                .sample(&mut piece.hi.clone())
                .expect("plane distance sample");
            d.state.roots.clear();
            d.state.fresh = true;
            d.state.first_new = None;
            seek(&mut d, &lo, &hi, 0);
            let roots = d.state.roots.clone();
            if roots.is_empty() {
                if lo.f[0] > 0.0 {
                    if out.is_empty() {
                        piece.lo.overwrite(NULL_VALUE, 0);
                        out.push(piece);
                    }
                    // Otherwise the stretch is dropped.
                } else {
                    out.push(piece);
                }
                continue;
            }
            if lo.f[0] > 0.0 && roots[0].entry == RootType::Positive {
                piece.lo = d.cf.cvec(&roots[0].at);
            }
            let saved_hi = piece.hi.clone();
            let mut i = 0;
            while i < roots.len() {
                if roots[i].leave == RootType::Positive {
                    piece.hi = d.cf.cvec(&roots[i].at);
                    i += 1;
                    while i < roots.len() && roots[i].entry != RootType::Positive {
                        i += 1;
                    }
                    if i >= roots.len() {
                        break;
                    }
                    out.push(piece);
                    piece = ChordPiece {
                        lo: d.cf.cvec(&roots[i].at),
                        hi: saved_hi.clone(),
                    };
                }
                i += 1;
            }
            out.push(piece);
        }
        while out.len() > 1 && out[0].lo.t == NULL_VALUE {
            out.remove(0);
        }
        self.pieces = out;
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

    #[test]
    fn a_chord_is_trimmed_to_the_inner_side_of_a_plane() {
        let l = KernelCurve::Straight {
            root: Point3::new(0.0, 0.0, 0.0),
            direction: Vector3::new(1.0, 0.0, 0.0),
            scale: 1.0,
            subset: Interval::unbounded(),
        };
        let mut c = Chord::new(&l, 0.0, 2.0);
        c.trim_with_plane([1.0, 0.0, 0.0], [1.0, 0.0, 0.0], 0.0);
        assert_eq!(c.pieces.len(), 1);
        assert!((c.pieces[0].lo.t - 0.0).abs() < 1e-12);
        assert!((c.pieces[0].hi.t - 1.0).abs() < 1e-9);
        c.trim_with_plane([0.5, 0.0, 0.0], [-1.0, 0.0, 0.0], 0.0);
        assert!((c.pieces[0].lo.t - 0.5).abs() < 1e-9);
        assert!((c.pieces[0].hi.t - 1.0).abs() < 1e-9);
        assert!(!c.is_null());
        // A plane with the whole chord outside it leaves nothing.
        c.trim_with_plane([3.0, 0.0, 0.0], [-1.0, 0.0, 0.0], 0.0);
        assert!(c.is_null());
    }
}

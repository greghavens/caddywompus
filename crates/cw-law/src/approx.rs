//! The kernel's approximation of a curve by a cubic spline within a tolerance.
//!
//! The parameter range is split at the curve's breaks into pieces, and each piece is tested
//! against the cubic that matches the curve's points and first derivatives at its ends: a
//! quick bound first, then the largest distance between the curve and the cubic, found by the
//! one-variable maximum search. A piece that fails is shortened by a factor worked out from
//! how far off it was and tried again; a piece that passes is kept, and the next starts where
//! it ended. The curve's points are kept in a cache sorted by parameter, so that a piece's end
//! is evaluated once and shared with the next piece.

use cw_geom::kernel::cvec::{NULL_VALUE, RESNOR, is_zero, normalise};
use cw_geom::kernel::function::{Finder, RootFunction};
use cw_geom::kernel::fval::Fval;
use cw_geom::kernel::spline_curve::Bs3;

use crate::Result;
use crate::fmax::find_maximum;
use crate::hull::check_hull;
use crate::interval::RESABS;
use crate::lawcur::Evaluated;
use crate::problem::{LawError, Problems};

/// The kernel's knot tolerance.
const KNOTTOL: f64 = 1e-10;

/// The algorithm version from which the current rules apply throughout.
const LATEST_RULES: i32 = 0x2143a0;

/// The kernel's root-finder side codes.
const SIDE_LEFT: i32 = 0x4c;
const SIDE_RIGHT: i32 = 0x52;

/// What the approximation needs of a curve.
pub(crate) trait ApproxCurve {
    /// The point and its first `nd` derivatives at `t` from `side`; `None` where the point
    /// cannot be evaluated.
    fn evaluate(
        &self,
        p: &mut dyn Problems,
        t: f64,
        side: i32,
        nd: usize,
    ) -> Result<Option<Evaluated>>;
    /// The curve's whole parameter range.
    fn param_range(&self) -> (f64, f64);
    /// Whether the curve's ends meet.
    fn closed(&self) -> bool;
    /// Whether the curve also runs on smoothly through its ends.
    fn periodic(&self) -> bool;
    /// Sorted parameters at which a new piece must start.
    fn discontinuities(&self, p: &mut dyn Problems) -> Result<Vec<f64>>;
    /// Whether the curve has points the kernel refuses (its hull test is then skipped).
    fn has_illegal_points(&self) -> bool;
}

/// Why an approximation failed, and where.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Failure {
    /// The parameter at which it failed.
    pub t: f64,
    /// The kernel's code: 0 a sample failed, 1 a point could not be evaluated, 2 the curve
    /// has a kink or a piece shrank onto one point, 3 a piece became shorter than the knot
    /// tolerance, 4 too many pieces, 5 a point lies beyond the coordinate limit.
    pub code: i32,
}

/// The settings of one approximation.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Settings {
    /// Accept zero derivatives and curves that run back onto themselves.
    pub allow_kinks: bool,
    /// Keep the spline even when its hull test fails.
    pub keep_on_hull_failure: bool,
    /// Work to a tolerance `5·resabs` tighter, but at least `15·resabs`.
    pub reduce_tolerance: bool,
    /// Skip the quick chord test.
    pub skip_chord_test: bool,
    /// The point tolerance of the hull test.
    pub hull_resabs: f64,
    /// The most pieces; none when not positive.
    pub max_pieces: i32,
    /// The largest coordinate accepted; none when not positive.
    pub coord_limit: f64,
}

/// A cached curve point.
#[derive(Clone, Debug)]
pub(crate) struct Node {
    pub t: f64,
    pub side: i32,
    /// How many derivatives were evaluated; negative when the point itself failed.
    pub level: i32,
    pub p: [f64; 3],
    pub d: [[f64; 3]; 2],
    next: Option<usize>,
}

/// The state of one approximation: the kernel's curve segment function.
pub(crate) struct Segm<'a, C: ApproxCurve + ?Sized> {
    curve: &'a C,
    pub(crate) p: &'a mut dyn Problems,
    finder: Finder,
    range: (f64, f64),
    tol: f64,
    tol2: f64,
    pub(crate) knots: Vec<f64>,
    breaks: Vec<f64>,
    settings: Settings,
    pub(crate) fail: Option<Failure>,
    maxerr: f64,
    pub(crate) nodes: Vec<Node>,
    head: Option<usize>,
    lo: usize,
    hi: usize,
    /// The first error the law raised inside a sample, kept until the search returns.
    error: Option<LawError>,
    /// The curve points behind the samples the maximum search took, for its sameness test.
    samples: Vec<Node>,
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn len(v: [f64; 3]) -> f64 {
    ((v[0] * v[0] + v[1] * v[1]) + v[2] * v[2]).sqrt()
}

/// The SSE `maxsd`: `a` when it compares above `b`, otherwise `b`.
fn maxsd(a: f64, b: f64) -> f64 {
    if a > b { a } else { b }
}

/// Whether `a` and `b` lie within `tol` of each other, component by component and in length.
fn same_point(a: [f64; 3], b: [f64; 3], tol: f64) -> bool {
    let d = sub(a, b);
    if !(tol >= d[0] && d[0] >= -tol && tol >= d[1] && d[1] >= -tol && tol >= d[2] && d[2] >= -tol)
    {
        return false;
    }
    tol * tol >= d[1] * d[1] + d[0] * d[0] + d[2] * d[2]
}

#[allow(clippy::neg_cmp_op_on_partial_ord)]
impl<'a, C: ApproxCurve + ?Sized> Segm<'a, C> {
    fn evaluate_node(&mut self, t: f64, side: i32) -> Result<Node> {
        let e = self.curve.evaluate(self.p, t, side, 2)?;
        let mut n = Node {
            t,
            side,
            level: -1,
            p: [0.0; 3],
            d: [[0.0; 3]; 2],
            next: None,
        };
        if let Some(e) = e {
            n.level = e.derivs.len() as i32;
            n.p = e.point;
            for (k, v) in e.derivs.iter().take(2).enumerate() {
                n.d[k] = *v;
            }
        }
        Ok(n)
    }

    /// The curve point a sample was taken at: the latest one taken at its parameter and side.
    fn sample_point(&self, v: &Fval) -> Option<&Node> {
        let side = i32::from(v.side);
        self.samples
            .iter()
            .rev()
            .chain(self.nodes.iter().rev())
            .find(|n| n.t == v.t && n.side == side)
    }

    fn set_fail(&mut self, t: f64, code: i32) {
        self.fail = Some(Failure { t, code });
    }

    /// The kernel's check of a new cached point: it must evaluate, its first derivative must
    /// not vanish unless kinks are allowed, and it must lie within the coordinate limit.
    fn check(&mut self, i: usize) -> bool {
        let n = &self.nodes[i];
        if n.level < 0 {
            let t = n.t;
            self.set_fail(t, 1);
            return false;
        }
        if is_zero(n.d[0], RESABS) && !self.settings.allow_kinks {
            let t = n.t;
            self.set_fail(t, 2);
            return false;
        }
        let lim = self.settings.coord_limit;
        if lim > 0.0
            && self.p.version() >= LATEST_RULES
            && (n.p[0].abs() > lim || n.p[1].abs() > lim || n.p[2].abs() > lim)
        {
            let t = n.t;
            self.set_fail(t, 5);
            return false;
        }
        true
    }

    /// The cached point at `t` from `side`, searching from `hint` (or the head of the cache)
    /// and adding it where it is missing.
    fn point(&mut self, t: f64, side: i32, hint: Option<usize>) -> Result<usize> {
        let mut prev = hint;
        let mut node = if hint.is_some() { hint } else { self.head };
        while let Some(i) = node {
            let nt = self.nodes[i].t;
            if nt > t {
                break;
            }
            let advance = if t > nt {
                true
            } else if side == -1 {
                if self.nodes[i].side == 1 {
                    break;
                }
                false
            } else {
                side == 1 && self.nodes[i].side == -1
            };
            if !advance {
                return Ok(i);
            }
            prev = Some(i);
            node = self.nodes[i].next;
        }
        let mut n = self.evaluate_node(t, side)?;
        let idx = self.nodes.len();
        match prev {
            Some(pv) => {
                n.next = self.nodes[pv].next;
                self.nodes.push(n);
                self.nodes[pv].next = Some(idx);
            }
            None => {
                n.next = self.head;
                self.nodes.push(n);
                self.head = Some(idx);
            }
        }
        self.check(idx);
        Ok(idx)
    }

    /// The kernel's check of a piece from `a` to `b`: both ends pass the point check, and
    /// where the ends coincide the piece must not be a kink unless kinks are allowed, and must
    /// not be shorter than the knot tolerance.
    fn check_piece(&mut self, a: usize, b: usize) -> bool {
        if !self.check(a) || !self.check(b) {
            return false;
        }
        let (at, bt) = (self.nodes[a].t, self.nodes[b].t);
        if same_point(self.nodes[a].p, self.nodes[b].p, RESABS) {
            let kink = if bt - at > 1e-11 {
                let a_kink = !self.at_break(at) && !(1e-11 > at - self.range.0);
                let b_kink = !self.at_break(bt) && !(1e-11 > self.range.1 - bt);
                if a_kink || b_kink {
                    true
                } else {
                    if self.tol > (bt - at).abs() {
                        return false;
                    }
                    false
                }
            } else {
                true
            };
            if kink && !self.settings.allow_kinks {
                self.set_fail(at, 2);
                return false;
            }
        }
        if KNOTTOL > (at - bt).abs() {
            self.set_fail(at, 3);
            return false;
        }
        true
    }

    /// The distance from the curve point `c` to the cubic through the piece's ends, with its
    /// first two derivatives; `None` once the approximation has failed.
    fn hermite(&self, c: &Node) -> Option<Fval> {
        let a = &self.nodes[self.lo];
        let b = &self.nodes[self.hi];
        let h = b.t - a.t;
        let s = (c.t - a.t) / h;
        let s2 = s * s;
        let b11 = s2 * s - s2;
        let h01 = (s2 - b11) - b11;
        let h10 = (s - s2) + b11;
        let h00 = 1.0 - h01;
        let ha = [h * a.d[0][0], h * a.d[0][1], h * a.d[0][2]];
        let hb = [h * b.d[0][0], h * b.d[0][1], h * b.d[0][2]];
        let hp = [
            ((h00 * a.p[0] + h01 * b.p[0]) + ha[0] * h10) + hb[0] * b11,
            ((h01 * b.p[1] + h00 * a.p[1]) + ha[1] * h10) + hb[1] * b11,
            ((h01 * b.p[2] + h00 * a.p[2]) + ha[2] * h10) + hb[2] * b11,
        ];
        let q = s2 * 3.0 - s - s;
        let dh10 = ((1.0 - s) - s) + q;
        let s6 = s * 6.0;
        let dh01 = s6 * (1.0 - s);
        let c6 = (6.0 - s6) - s6;
        let ab = sub(b.p, a.p);
        let mut d1 = [0.0; 3];
        let mut d2 = [0.0; 3];
        for k in 0..3 {
            d1[k] = (ha[k] * dh10 + ab[k] * dh01) + hb[k] * q;
            d2[k] = (ha[k] * (s6 - 4.0) + ab[k] * c6) + hb[k] * (s6 - 2.0);
        }
        if self.fail.is_some() {
            return None;
        }
        let dv = sub(c.p, hp);
        let f = len(dv);
        let (mut f1, mut f2) = (NULL_VALUE, NULL_VALUE);
        let level = c.level;
        if level > 0 {
            let e = sub(c.d[0], [d1[0] / h, d1[1] / h, d1[2] / h]);
            f1 = if f.abs() > RESNOR {
                ((e[1] * dv[1] + e[0] * dv[0]) + e[2] * dv[2]) / f
            } else {
                len(e)
            };
            if level > 1 {
                let hh = h * h;
                let g = sub(c.d[1], [d2[0] / hh, d2[1] / hh, d2[2] / hh]);
                f2 = if f.abs() > RESNOR {
                    ((((e[1] * e[1] + e[0] * e[0]) + e[2] * e[2])
                        + ((g[1] * dv[1] + g[0] * dv[0]) + g[2] * dv[2]))
                        - f1 * f1)
                        / f
                } else if f1.abs() > RESNOR {
                    ((g[1] * e[1] + g[0] * e[0]) + g[2] * e[2]) / f1
                } else {
                    len(g)
                };
            }
        }
        let mut v = Fval::new(c.t, f, f1, f2, 0);
        v.side = c.side as i8;
        Some(v)
    }

    /// The test of the current piece: below 1 the factor to shorten it by, 1 when it passes,
    /// null when it failed.
    #[allow(clippy::neg_cmp_op_on_partial_ord)]
    fn test_piece(&mut self, hint: usize) -> Result<f64> {
        if !self.check_piece(self.lo, self.hi) {
            return Ok(NULL_VALUE);
        }
        let tol = self.tol;
        if tol > 0.0 {
            let a = self.nodes[self.lo].clone();
            let b = self.nodes[self.hi].clone();
            let h = b.t - a.t;
            if !self.settings.skip_chord_test {
                let d = sub(b.p, a.p);
                let c = h * (1.0 / 3.0);
                let q = ((d[1] - (b.d[0][1] + a.d[0][1]) * c) * d[1]
                    + (d[0] - (b.d[0][0] + a.d[0][0]) * c) * d[0])
                    + (d[2] - (b.d[0][2] + a.d[0][2]) * c) * d[2];
                if 0.0 > q {
                    return Ok(0.5);
                }
            }
            let e = h * 0.5;
            let v: Vec<f64> = (0..3)
                .map(|k| (a.d[0][k] - b.d[0][k]) + (b.d[1][k] + a.d[1][k]) * e)
                .collect();
            let bound = (((v[0] * v[0] + v[1] * v[1]) + v[2] * v[2]) * (h * h)) * 0.0009765625;
            if bound > self.tol2 {
                let r = (self.tol2 / bound).sqrt().sqrt().sqrt() * 0.95;
                return Ok(maxsd(r, 0.5));
            }
        }
        let lo_t = self.nodes[self.lo].t;
        let hi_t = self.nodes[self.hi].t;
        let side = if self.p.version() < LATEST_RULES {
            0
        } else {
            -1
        };
        let mid = self.point(lo_t + (hi_t - lo_t) * 0.5, side, Some(hint))?;
        let c = self.nodes[mid].clone();
        let Some(fm) = self.hermite(&c) else {
            self.set_fail(lo_t, 0);
            return Ok(NULL_VALUE);
        };
        if tol > 0.0 && fm.f[0] > tol {
            return Ok(maxsd((tol / fm.f[0]).sqrt().sqrt() * 0.95, 0.5));
        }
        let a = self.nodes[self.lo].clone();
        let b = self.nodes[self.hi].clone();
        let flo = self.hermite(&a);
        let fhi = self.hermite(&b);
        let (Some(flo), Some(fhi)) = (flo, fhi) else {
            return Ok(NULL_VALUE);
        };
        if self.fail.is_some() {
            return Ok(NULL_VALUE);
        }
        let m1 = find_maximum(self, &flo, &fm);
        let m2 = find_maximum(self, &fm, &fhi);
        if let Some(e) = self.error.take() {
            return Err(e);
        }
        if self.fail.is_some() {
            return Ok(NULL_VALUE);
        }
        let (Some(m1), Some(m2)) = (m1, m2) else {
            return Err(LawError::Crash(
                "the maximum search returns nothing on a piece that has not failed",
            ));
        };
        let e = maxsd(m1.f[0], m2.f[0]);
        if tol > 0.0 && e > tol {
            return Ok(maxsd((tol / e).sqrt().sqrt() * 0.9, 0.5));
        }
        self.maxerr = maxsd(self.maxerr, e);
        Ok(1.0)
    }

    /// Drops the cached points strictly between `t0` and `t1`.
    fn prune(&mut self, t0: f64, t1: f64) {
        let mut prev: Option<usize> = None;
        let mut node = self.head;
        while let Some(i) = node {
            if !(t0 >= self.nodes[i].t) {
                break;
            }
            prev = Some(i);
            node = self.nodes[i].next;
        }
        while let Some(i) = node {
            if !(t1 > self.nodes[i].t) {
                break;
            }
            node = self.nodes[i].next;
        }
        match prev {
            Some(pv) => self.nodes[pv].next = node,
            None => self.head = node,
        }
    }

    fn at_break(&self, t: f64) -> bool {
        let i = self.breaks.partition_point(|&v| v < t - RESNOR);
        self.breaks.get(i).is_some_and(|&v| v <= t + RESNOR)
    }

    /// The kernel's first split of the range: its ends, the curve's breaks inside it, and the
    /// midpoint of a closed curve approximated whole.
    fn segment(&mut self) {
        let (lo, hi) = self.range;
        let (clo, chi) = self.curve.param_range();
        let whole = self.curve.closed() && (hi - lo) > (chi - clo) - RESNOR;
        self.knots.clear();
        self.knots.push(lo);
        for &d in &self.breaks {
            if d > hi - RESNOR {
                break;
            }
            if d > RESNOR + lo {
                self.knots.push(d);
            }
        }
        if whole && self.knots.len() == 1 {
            self.knots.push((hi + lo) * 0.5);
        }
        self.knots.push(hi);
    }
}

impl<C: ApproxCurve + ?Sized> RootFunction for Segm<'_, C> {
    fn state(&mut self) -> &mut Finder {
        &mut self.finder
    }

    fn epsilon(&self) -> f64 {
        RESABS
    }

    fn fval(&mut self, t: f64, side: i32) -> Option<Fval> {
        let s = match side {
            SIDE_LEFT => -1,
            SIDE_RIGHT => 1,
            _ => 0,
        };
        let n = match self.evaluate_node(t, s) {
            Ok(n) => n,
            Err(e) => {
                self.error.get_or_insert(e);
                return None;
            }
        };
        let v = self.hermite(&n);
        self.samples.push(n);
        v
    }

    fn flat(&self, v: &Fval) -> bool {
        RESNOR > v.f[1] && v.f[1] > -RESNOR
    }

    #[allow(clippy::neg_cmp_op_on_partial_ord)]
    fn fvals_equal(&self, a: &Fval, b: &Fval) -> bool {
        let dt = b.t - a.t;
        if 1e-11 > dt {
            return true;
        }
        if dt > 1.0 {
            return false;
        }
        // The kernel reads the curve points the samples were taken at.
        let (Some(ca), Some(cb)) = (self.sample_point(a), self.sample_point(b)) else {
            return false;
        };
        let d = ca.d[0];
        let lr = RESABS;
        let (x, y, z) = (dt * d[0], dt * d[1], dt * d[2]);
        if !(lr * lr >= (y * y + x * x) + z * z) {
            return false;
        }
        same_point(ca.p, cb.p, lr)
    }
}

/// How the ends of a built spline meet.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SplineForm {
    /// Apart.
    Open,
    /// Meeting.
    Closed,
    /// Meeting, the curve running on smoothly through them.
    Periodic,
}

/// Keep a short tangent handle at a stationary endpoint. The second
/// derivative points into the span at either end when the first vanishes.
fn kink_handle(node: &Node, side: f64) -> [f64; 3] {
    let mut tangent = normalise(node.d[0]);
    if tangent == [0.; 3] {
        tangent = normalise(node.d[1]).map(|x| x * side);
    }
    std::array::from_fn(|k| node.p[k] + side * tangent[k] * 5. * RESABS)
}

/// Adjust the opposite handle when curvature also vanishes. Only a reversal
/// of the polygon's turn needs correction. Project the chord onto the far
/// handle's line in the plane of the two tangent directions.
fn opposite_handle(a: [f64; 3], b: [f64; 3], c: [f64; 3], d: [f64; 3]) -> [f64; 3] {
    use cw_math::Vector3;
    let [start, mid, end] = [sub(b, a), sub(c, b), sub(d, c)].map(Vector3::from);
    if start.cross(mid).dot(mid.cross(end)) > 0. {
        return c;
    }
    let u = Vector3::from(normalise(start.into()));
    let v = Vector3::from(normalise((-end).into()));
    let chord = Vector3::from(sub(d, a));
    let length = chord.length();
    let axis = u.cross(v);
    let tol = if length <= RESABS {
        RESABS
    } else {
        RESABS / length
    };
    if is_zero(axis.into(), tol) {
        if u.dot(v) <= 0. && length < end.length() {
            return (Vector3::from(d) + v * (end.length() - 10. * RESABS)).into();
        }
        return c;
    }
    let normal = u.cross(axis);
    let divisor = normal.dot(v);
    if divisor.abs() <= RESNOR {
        return c;
    }
    let mut distance = normal.dot(chord) / divisor;
    if distance.abs() < 5. * RESABS {
        distance = 5. * RESABS;
    }
    let projected = (Vector3::from(d) - v * distance).into();
    if same_point(projected, b, 5. * RESABS) {
        (Vector3::from(b) + start).into()
    } else {
        projected
    }
}

/// The kernel's error for a spline whose knot range is empty.
const BAD_KNOTS: u32 = 0x157c1;

impl<C: ApproxCurve + ?Sized> Segm<'_, C> {
    /// The form the built spline is given: periodic with the curve, closed when the curve is
    /// closed and approximated whole, otherwise open.
    fn spline_form(&self) -> SplineForm {
        if self.curve.periodic() {
            return SplineForm::Periodic;
        }
        let (clo, chi) = self.curve.param_range();
        if self.curve.closed() && (self.range.1 - self.range.0) > (chi - clo) - RESNOR {
            SplineForm::Closed
        } else {
            SplineForm::Open
        }
    }

    /// The kernel's cubic spline through the pieces: each knot of multiplicity three (four at
    /// the ends), each piece's inner control points a third of the piece along the curve's
    /// derivatives at its ends. Nothing is built where a point fails on the way.
    pub(crate) fn build(&mut self) -> Result<Option<(Bs3, SplineForm)>> {
        let n = self.knots.len();
        let mut points = vec![[0.0; 3]; 3 * n - 2];
        let mut knots = vec![0.0; 3 * n + 2];
        for k in knots.iter_mut().take(4) {
            *k = self.knots[0];
        }
        let mut hint: Option<usize> = None;
        for i in 1..n {
            for j in 0..3 {
                knots[3 * i + 1 + j] = self.knots[i];
            }
            let lo = self.point(self.knots[i - 1], 1, hint)?;
            self.lo = lo;
            let hi = self.point(self.knots[i], -1, Some(lo))?;
            self.hi = hi;
            let a = self.nodes[lo].clone();
            let b = self.nodes[hi].clone();
            if i == 1 {
                points[0] = a.p;
            } else if self.at_break(a.t) && !same_point(points[3 * i - 3], a.p, RESABS) {
                // Adjacent cubics share a control point. Never bridge a jump in position.
                self.set_fail(a.t, 2);
                return Ok(None);
            }
            let c = (b.t - a.t) * (1.0 / 3.0);
            let ca = [c * a.d[0][0], c * a.d[0][1], c * a.d[0][2]];
            let cb = [c * b.d[0][0], c * b.d[0][1], c * b.d[0][2]];
            points[3 * i - 2] = [ca[0] + a.p[0], ca[1] + a.p[1], ca[2] + a.p[2]];
            points[3 * i - 1] = sub(b.p, cb);
            points[3 * i] = b.p;
            if self.settings.allow_kinks {
                let j = 3 * i - 2;
                if is_zero(ca, RESABS) {
                    points[j] = kink_handle(&a, 1.);
                    if is_zero(a.d[1], RESABS) {
                        points[j + 1] = opposite_handle(a.p, points[j], points[j + 1], b.p);
                    }
                }
                if is_zero(cb, RESABS) {
                    points[j + 1] = kink_handle(&b, -1.);
                    if is_zero(b.d[1], RESABS) {
                        points[j] = opposite_handle(b.p, points[j + 1], points[j], a.p);
                    }
                }
            }
            hint = Some(hi);
        }
        knots[3 * n + 1] = self.knots[n - 1];
        let form = self.spline_form();
        if self.fail.is_some() {
            return Ok(None);
        }
        let span = knots[knots.len() - 1] - knots[0];
        if span.abs() < RESNOR && span <= 1e-10 {
            return Err(LawError::Hard(BAD_KNOTS));
        }
        let spline = Bs3 {
            degree: 3,
            knots,
            points,
            weights: None,
            periodic: false,
        };
        Ok(Some((spline, form)))
    }
}

/// The version from which a piece that collapses with only two knots left fails.
const TWO_KNOT_FAILURE_FROM: i32 = 0x216ab0;

/// The version from which a collapsing last piece removes the knot before it.
const LAST_PIECE_RULE_FROM: i32 = 0x20a760;

/// What the piece search leaves: the pieces' knots, the curve points cached at them, and how
/// it ended.
pub(crate) struct Pieces<'a, C: ApproxCurve + ?Sized> {
    /// The search's state, holding the knots and the cached points.
    pub segm: Segm<'a, C>,
    /// Whether the search covered the whole range.
    pub ok: bool,
    /// The tolerance the search worked to.
    pub tol: f64,
}

/// The kernel's search for pieces of `curve` over `[lo, hi]` that each lie within `tol` of the
/// cubic through their ends.
#[allow(clippy::neg_cmp_op_on_partial_ord)]
pub(crate) fn find_pieces<'a, C: ApproxCurve + ?Sized>(
    curve: &'a C,
    p: &'a mut dyn Problems,
    range: (f64, f64),
    tol_in: f64,
    settings: Settings,
) -> Result<Pieces<'a, C>> {
    let tol = if settings.reduce_tolerance {
        maxsd(RESABS * 15.0, tol_in - RESABS * 5.0)
    } else {
        tol_in
    };
    let version = p.version();
    let mut settings = settings;
    if version < LAST_PIECE_RULE_FROM {
        settings.skip_chord_test = true;
    }
    let breaks = curve.discontinuities(p)?;
    let mut s = Segm {
        breaks,
        curve,
        p,
        finder: Finder::default(),
        range,
        tol,
        tol2: tol * tol,
        knots: Vec::new(),
        settings,
        fail: None,
        maxerr: 0.0,
        nodes: Vec::new(),
        head: None,
        lo: 0,
        hi: 0,
        error: None,
        samples: Vec::new(),
    };
    s.segment();
    let mut ok = true;
    let mut i = 1usize;
    let mut hint: Option<usize> = None;
    'outer: while i < s.knots.len() {
        let (mut side_lo, mut side_hi) = (1, -1);
        let mut t = s.knots[i - 1];
        let mut h = s.knots[i] - t;
        let mut removed = false;
        while s.knots[i] - RESNOR > t {
            let lo = s.point(t, side_lo, hint)?;
            hint = Some(lo);
            let hi = s.point(t + h, side_hi, Some(lo))?;
            s.lo = lo;
            s.hi = hi;
            if s.fail.is_some() {
                ok = false;
                break 'outer;
            }
            let r = s.test_piece(lo)?;
            if s.fail.is_some() {
                ok = false;
                break 'outer;
            }
            if r == NULL_VALUE {
                let n = s.knots.len();
                if n == 2 && version >= TWO_KNOT_FAILURE_FROM {
                    s.set_fail(t, 2);
                    ok = false;
                    break 'outer;
                }
                if i == n - 1 && version >= LAST_PIECE_RULE_FROM {
                    s.knots.remove(n - 2);
                } else {
                    s.knots.remove(i);
                    removed = true;
                }
                break;
            }
            if 1.0 > r {
                h *= r;
                if version < LATEST_RULES {
                    side_hi = 0;
                }
                continue;
            }
            let end = t + h;
            // Older versions discard previous knots as well as interior samples.
            // Building the spline then evaluates those endpoints again from each side.
            let start = if version < LATEST_RULES {
                range.0 - 1.0
            } else {
                t
            };
            s.prune(start, end);
            hint = None;
            t = end;
            h = s.knots[i] - t;
            if s.knots[i] - RESNOR > t {
                let n = s.knots.len();
                if i != 0 && i != n - 1 && !s.at_break(s.knots[i]) {
                    s.knots[i] = t;
                } else {
                    s.knots.insert(i, t);
                }
            }
            if version < LATEST_RULES {
                side_lo = 0;
            }
        }
        let max = s.settings.max_pieces;
        if max > 0 && s.knots.len() as i32 > max {
            s.set_fail(t, 4);
            ok = false;
            break;
        }
        if !removed {
            i += 1;
        }
    }
    Ok(Pieces { segm: s, ok, tol })
}

/// What one approximation gives: the spline with its form, the largest error the pieces
/// showed, and where the search failed.
pub(crate) struct Approx {
    pub spline: Option<(Bs3, SplineForm)>,
    pub max_err: f64,
    pub fail: Option<Failure>,
}

/// The kernel's `bs3_curve_approximator::make_approx` with no clash list asked for: the piece
/// search, then the spline through the pieces, dropped when its control polygon fails the hull
/// test (unless the settings keep it).
pub(crate) fn make_approx<C: ApproxCurve + ?Sized>(
    curve: &C,
    p: &mut dyn Problems,
    range: (f64, f64),
    tol: f64,
    settings: Settings,
) -> Result<Approx> {
    let mut r = find_pieces(curve, p, range, tol, settings)?;
    let mut spline = None;
    let fail;
    if r.segm.fail.is_none() {
        spline = r.segm.build()?;
        fail = r.segm.fail;
        if let Some((bs, form)) = &spline
            && !curve.has_illegal_points()
        {
            let closed = *form != SplineForm::Open;
            if !settings.keep_on_hull_failure && !check_hull(bs, closed, settings.hull_resabs) {
                spline = None;
            }
        }
    } else {
        fail = r.segm.fail;
    }
    let max_err = if r.ok && fail.is_none() {
        let mut e = r.segm.maxerr;
        if r.tol != tol {
            e += RESABS * 5.0;
        }
        if 1e-11 > e { 0.0 } else { e }
    } else {
        0.0
    };
    Ok(Approx {
        spline,
        max_err,
        fail,
    })
}

impl ApproxCurve for crate::lawcur::LawCurve {
    fn evaluate(
        &self,
        p: &mut dyn Problems,
        t: f64,
        side: i32,
        nd: usize,
    ) -> Result<Option<Evaluated>> {
        crate::lawcur::LawCurve::evaluate(self, p, t, side, nd)
    }

    fn param_range(&self) -> (f64, f64) {
        self.range()
    }

    fn closed(&self) -> bool {
        self.form() != crate::lawcur::Form::Open
    }

    fn periodic(&self) -> bool {
        self.form() == crate::lawcur::Form::Periodic
    }

    fn discontinuities(&self, p: &mut dyn Problems) -> Result<Vec<f64>> {
        let (lo, hi) = self.range();
        let points = crate::singular::singularities(p, self.law(), lo, hi)?;
        Ok(points.at.into_iter().next().unwrap_or_default())
    }

    fn has_illegal_points(&self) -> bool {
        false
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::lawcur::LawCurve;
    use crate::{Session, str_to_law};

    fn curve(text: &str, lo: f64, hi: f64) -> LawCurve {
        let s = &mut { Session::STOP };
        let law = str_to_law(text.as_bytes(), &[], s).unwrap().unwrap();
        LawCurve::new(s, law, lo, hi).unwrap()
    }

    const SETTINGS: Settings = Settings {
        allow_kinks: false,
        keep_on_hull_failure: false,
        reduce_tolerance: false,
        skip_chord_test: false,
        hull_resabs: RESABS,
        max_pieces: 50000,
        coord_limit: 1e18,
    };

    /// The largest distance, over many samples, between the curve and each piece's cubic.
    fn worst(c: &LawCurve, knots: &[f64]) -> f64 {
        let s = &mut { Session::STOP };
        let mut worst: f64 = 0.0;
        for w in knots.windows(2) {
            let (a, b) = (w[0], w[1]);
            let ea = c.evaluate(s, a, 1, 1).unwrap().unwrap();
            let eb = c.evaluate(s, b, -1, 1).unwrap().unwrap();
            let h = b - a;
            for k in 1..50 {
                let u = k as f64 / 50.0;
                let (h00, h10, h01, h11) = (
                    2.0 * u * u * u - 3.0 * u * u + 1.0,
                    u * u * u - 2.0 * u * u + u,
                    -2.0 * u * u * u + 3.0 * u * u,
                    u * u * u - u * u,
                );
                let e = c.evaluate(s, a + u * h, 0, 0).unwrap().unwrap();
                let mut d2 = 0.0;
                for j in 0..3 {
                    let hp = h00 * ea.point[j]
                        + h10 * h * ea.derivs[0][j]
                        + h01 * eb.point[j]
                        + h11 * h * eb.derivs[0][j];
                    d2 += (e.point[j] - hp) * (e.point[j] - hp);
                }
                worst = worst.max(d2.sqrt());
            }
        }
        worst
    }

    #[test]
    fn pieces_of_a_circle_lie_within_the_tolerance() {
        let c = curve("VEC(COS(X),SIN(X),0)", 0.0, std::f64::consts::PI);
        let s = &mut { Session::STOP };
        let r = find_pieces(&c, s, c.range(), 1e-4, SETTINGS).unwrap();
        assert!(r.ok);
        let knots = r.segm.knots.clone();
        assert!(knots.len() > 3, "{knots:?}");
        assert_eq!(knots[0], 0.0);
        assert_eq!(*knots.last().unwrap(), std::f64::consts::PI);
        assert!(knots.windows(2).all(|w| w[0] < w[1]));
        assert!(worst(&c, &knots) <= 1e-4 * 1.01, "{}", worst(&c, &knots));
    }

    #[test]
    fn the_spline_runs_through_the_curve_at_its_knots() {
        let c = curve("VEC(COS(X),SIN(X),X)", 0.0, 3.0);
        let s = &mut { Session::STOP };
        let mut r = find_pieces(&c, s, c.range(), 1e-5, SETTINGS).unwrap();
        let knots = r.segm.knots.clone();
        let (bs, form) = r.segm.build().unwrap().unwrap();
        assert_eq!(form, SplineForm::Open);
        assert_eq!(bs.points.len(), 3 * knots.len() - 2);
        assert_eq!(bs.knots.len(), 3 * knots.len() + 2);
        let s2 = &mut { Session::STOP };
        for &k in &knots[1..knots.len() - 1] {
            let e = c.evaluate(s2, k, 1, 1).unwrap().unwrap();
            let v = bs.evaluate_sided(k, 1, 1);
            for j in 0..3 {
                assert!((v[0][j] - e.point[j]).abs() < 1e-12);
                assert!((v[1][j] - e.derivs[0][j]).abs() < 1e-9);
            }
        }
        assert!(worst(&c, &knots) <= 1e-5 * 1.01);
    }

    #[test]
    fn make_approx_keeps_a_spline_passing_its_hull_test() {
        let c = curve("VEC(COS(X),SIN(X),X)", 0.0, 3.0);
        let s = &mut { Session::STOP };
        let a = make_approx(&c, s, c.range(), 1e-5, SETTINGS).unwrap();
        assert!(a.fail.is_none());
        assert!(a.spline.is_some());
        assert!(a.max_err > 0.0 && a.max_err <= 1e-5);
    }

    #[test]
    fn make_approx_reports_where_it_failed() {
        let c = curve("VEC(X^2,X^3,0)", -1.0, 1.0);
        let s = &mut { Session::STOP };
        let a = make_approx(&c, s, c.range(), 1e-3, SETTINGS).unwrap();
        assert!(a.spline.is_none());
        assert_eq!(a.fail.map(|f| f.code), Some(2));
        assert_eq!(a.max_err, 0.0);
    }

    #[test]
    fn a_cubic_is_one_piece() {
        let c = curve("VEC(X,X^2,X^3)", 0.0, 1.0);
        let s = &mut { Session::STOP };
        let r = find_pieces(&c, s, c.range(), 1e-6, SETTINGS).unwrap();
        assert!(r.ok);
        assert_eq!(r.segm.knots, vec![0.0, 1.0]);
    }

    #[test]
    fn a_closed_curve_is_first_split_in_half() {
        let c = curve("VEC(COS(X),SIN(X),0)", 0.0, 2.0 * std::f64::consts::PI);
        let s = &mut { Session::STOP };
        let r = find_pieces(&c, s, c.range(), 1.0, SETTINGS).unwrap();
        assert!(r.ok);
        assert!(r.segm.knots.contains(&std::f64::consts::PI));
    }

    #[test]
    fn old_cache_discards_completed_spans_but_rebuilds_the_fit() {
        let c = curve("VEC(X,X^4,0)", 2., 3.);
        let s = &mut Session::STOP.at_version(LATEST_RULES - 1);
        let mut r = find_pieces(&c, s, c.range(), 1e-4, SETTINGS).unwrap();
        assert!(r.ok && r.segm.knots.len() > 2);
        assert_eq!(r.segm.nodes[r.segm.head.unwrap()].t, 3.);
        let (bs, _) = r.segm.build().unwrap().unwrap();
        assert_eq!(bs.points[0], [2., 16., 0.]);
        assert_eq!(bs.points.last(), Some(&[3., 81., 0.]));
    }

    #[test]
    fn stationary_end_handles_point_into_the_span_when_kinks_are_allowed() {
        for (lo, hi, index) in [(0., 1., 1), (-1., 0., 2)] {
            let c = curve("VEC(X^2,X^3,0)", lo, hi);
            let s = &mut { Session::STOP };
            let settings = Settings {
                allow_kinks: true,
                ..SETTINGS
            };
            let mut fit = find_pieces(&c, s, c.range(), 1e-3, settings).unwrap();
            let (bs, _) = fit.segm.build().unwrap().unwrap();
            assert_eq!(bs.points.len(), 4);
            assert_eq!(bs.points[index], [5. * RESABS, 0., 0.]);
        }
        let a = [0.; 3];
        let d = [1., 0., 0.];
        let handle = opposite_handle(a, [0.5, 0., 0.], [-1., 0., 0.], d);
        assert!((handle[0] - (-1. + 10. * RESABS)).abs() < 1e-12);
    }

    #[test]
    fn a_stationary_point_is_a_kink() {
        let c = curve("VEC(X^2,X^3,0)", -1.0, 1.0);
        let s = &mut { Session::STOP };
        let r = find_pieces(&c, s, c.range(), 1e-3, SETTINGS).unwrap();
        assert!(!r.ok);
        assert_eq!(r.segm.fail.map(|f| f.code), Some(2));
    }
}

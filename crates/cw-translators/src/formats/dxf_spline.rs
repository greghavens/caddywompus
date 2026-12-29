//! What the reference database's spline object derives from its curve when it is written
//! to DXF: the plane its control points lie in, the fit data it builds from a curve given
//! by control points, and how it names the parameterization of fit points.
//!
//! **Planarity.** One control point, or two equal ones, lie on a line with the Z axis as
//! normal. Two others lie on their line, whose normal is the Z axis when the line is
//! perpendicular to it and otherwise a unit vector perpendicular to the line. Three or more
//! lie on a line when every point is within the point tolerance (1e-10) of the line through
//! the two points farthest apart along one axis; else in a plane when every point is within
//! it of the plane through those two points and the point farthest from their line (normal
//! flipped away from minus X, Y and Z); else in no plane. The normal written is that of the
//! plane made from the result, which normalizes it again.
//!
//! **Fit data.** Only a cubic has any. Its fit points are the curve's points at its distinct
//! knots, its end tangents the first derivatives at the ends of its domain (none for a
//! periodic curve), its tolerance the point tolerance, and its parameterization the first of
//! the one asked for, uniform, square-root chord and chord that the fit points and knots
//! agree with to 1e-10, or custom.

use super::dxf_fit;
use super::dxf_nurbs::{
    Curve, EvalCache, Evaluator, GLOBAL_KNOT_TOLERANCE, POINT_TOLERANCE, build, make_non_periodic,
    make_periodic, repair_knots,
};

type V3 = [f64; 3];

/// The vector tolerance of the comparisons.
const VECTOR_TOLERANCE: f64 = 1e-12;

const Z_AXIS: V3 = [0.0, 0.0, 1.0];

fn length(v: V3) -> f64 {
    (v[1] * v[1] + v[0] * v[0] + v[2] * v[2]).sqrt()
}

/// `v` scaled to unit length when it is longer than the vector tolerance.
fn normalize(v: V3) -> V3 {
    let l = length(v);
    if VECTOR_TOLERANCE < l {
        let r = 1.0 / l;
        [r * v[0], r * v[1], r * v[2]]
    } else {
        v
    }
}

fn within(a: V3, b: V3, tolerance: f64) -> bool {
    let dx = a[0] - b[0];
    let dy = a[1] - b[1];
    let dz = a[2] - b[2];
    dy * dy + dx * dx + dz * dz <= tolerance * tolerance
}

fn vectors_equal(a: V3, b: V3) -> bool {
    within(a, b, VECTOR_TOLERANCE)
}

fn points_equal(a: V3, b: V3) -> bool {
    within(a, b, POINT_TOLERANCE)
}

fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn cross(a: V3, b: V3) -> V3 {
    [
        b[2] * a[1] - b[1] * a[2],
        b[0] * a[2] - a[0] * b[2],
        a[0] * b[1] - b[0] * a[1],
    ]
}

fn negated(v: V3) -> V3 {
    [-v[0], -v[1], -v[2]]
}

/// A vector perpendicular to `v`, before scaling.
fn ortho(v: V3) -> V3 {
    if 0.015625 <= v[0].abs() || 0.015625 <= v[1].abs() {
        return [-v[1], v[0], 0.0];
    }
    let r = [v[2], 0.0, -v[0]];
    if vectors_equal(r, [0.0; 3]) {
        [-v[1], v[0], 0.0]
    } else {
        r
    }
}

/// A unit vector perpendicular to `v`.
pub(crate) fn perpendicular(v: V3) -> V3 {
    normalize(ortho(v))
}

fn unit_length(v: V3) -> bool {
    let l = length(v);
    0.5 < l && vectors_equal(v, [v[0] / l, v[1] / l, v[2] / l])
}

fn perpendicular_to(a: V3, b: V3) -> bool {
    let unit = |v: V3| {
        let l = length(v);
        if VECTOR_TOLERANCE < l {
            let r = 1.0 / l;
            [v[0] * r, v[1] * r, v[2] * r]
        } else {
            v
        }
    };
    let (a, b) = (unit(a), unit(b));
    (b[1] * a[1] + b[0] * a[0] + b[2] * a[2]).abs() <= VECTOR_TOLERANCE
}

/// Minus one of the axes.
fn minus_axis(v: V3, axes: &[V3]) -> bool {
    axes.iter().any(|&a| vectors_equal(v, negated(a)))
}

const X_AXIS: V3 = [1.0, 0.0, 0.0];
const Y_AXIS: V3 = [0.0, 1.0, 0.0];

/// The two points farthest apart along one axis (the axis of the widest spread, the first
/// on a tie), when that spread is at least `tolerance`.
fn farthest(points: &[V3], tolerance: f64) -> Option<(usize, usize)> {
    if points.len() < 2 {
        return None;
    }
    let mut best = -1.0;
    let mut pair = (0, 0);
    for axis in 0..3 {
        let (mut lo, mut hi) = (points[0][axis], points[0][axis]);
        let (mut ilo, mut ihi) = (0, 0);
        for (i, p) in points.iter().enumerate().skip(1) {
            let v = p[axis];
            if lo <= v {
                if hi < v {
                    hi = v;
                    ihi = i;
                }
            } else {
                lo = v;
                ilo = i;
            }
        }
        if best < hi - lo {
            pair = (ilo, ihi);
            best = hi - lo;
        }
    }
    (tolerance <= best).then_some(pair)
}

/// The line the points lie on within `tolerance`: a point on it and its direction.
fn line_through(points: &[V3], tolerance: f64) -> Option<(V3, V3)> {
    match points.len() {
        0 => return None,
        1 => return Some((points[0], X_AXIS)),
        _ => {}
    }
    let (i0, i1) = farthest(points, tolerance)?;
    let (a, b) = (points[i0], points[i1]);
    let mut d = normalize(sub(b, a));
    if !unit_length(d) {
        return None;
    }
    if minus_axis(d, &[X_AXIS, Y_AXIS]) {
        d = negated(d);
    }
    for (i, &p) in points.iter().enumerate() {
        if i != i0 && i != i1 {
            let c = cross(d, sub(p, a));
            if tolerance * tolerance < c[1] * c[1] + c[0] * c[0] + c[2] * c[2] {
                return None;
            }
        }
    }
    let mid = [
        (b[0] + a[0]) * 0.5,
        (b[1] + a[1]) * 0.5,
        (b[2] + a[2]) * 0.5,
    ];
    Some((mid, d))
}

/// A plane as the geometry library keeps it: a point and two unit axes made from the
/// normal it was given.
struct Plane {
    origin: V3,
    u: V3,
    v: V3,
}

impl Plane {
    fn new(origin: V3, normal: V3) -> Self {
        let u = normalize(perpendicular(normal));
        let v = normalize(cross(normal, u));
        Plane { origin, u, v }
    }

    fn normal(&self) -> V3 {
        normalize(cross(self.u, self.v))
    }
}

/// The plane the points lie in within `tolerance`.
fn plane_through(points: &[V3], tolerance: f64) -> Option<Plane> {
    let n = points.len();
    if n == 0 {
        return None;
    }
    if n == 1 || (n == 2 && points_equal(points[0], points[1])) {
        return Some(Plane::new(points[0], Z_AXIS));
    }
    if n == 2 {
        let d = normalize(sub(points[1], points[0]));
        return Some(Plane::new(points[0], cross(d, perpendicular(d))));
    }
    let (i0, i1) = farthest(points, tolerance)?;
    let (a, b) = (points[i0], points[i1]);
    if points_equal(a, b) {
        return Some(Plane::new(a, Z_AXIS));
    }
    let u = normalize(sub(b, a));
    let (mut sx, mut sy, mut sz) = (0.0, 0.0, 0.0);
    let mut widest = -1.0;
    let mut i2 = 0;
    for (i, &p) in points.iter().enumerate() {
        sz += p[2];
        sy += p[1];
        sx += p[0];
        if i != i0 && i != i1 {
            let c = cross(u, sub(p, a));
            let d = c[1] * c[1] + c[0] * c[0] + c[2] * c[2];
            if widest < d {
                i2 = i;
                widest = d;
            }
        }
    }
    let across = || Plane::new(a, cross(u, perpendicular(u)));
    if widest < tolerance * tolerance {
        return Some(across());
    }
    let count = n as f64;
    let centre = [sx / count, sy / count, sz / count];
    let c = points[i2];
    let e1 = normalize(sub(a, c));
    let e2 = normalize(sub(b, c));
    let mut normal = normalize(cross(e1, e2));
    if !unit_length(normal) {
        return Some(across());
    }
    if minus_axis(normal, &[X_AXIS, Y_AXIS, Z_AXIS]) {
        normal = negated(normal);
    }
    let level = normal[1] * centre[1] + normal[0] * centre[0] + normal[2] * centre[2];
    for (i, &p) in points.iter().enumerate() {
        if i != i0
            && i != i1
            && i != i2
            && tolerance < ((normal[1] * p[1] + normal[0] * p[0] + normal[2] * p[2]) + -level).abs()
        {
            return None;
        }
    }
    Some(Plane::new(centre, normal))
}

/// How the control points lie: in no plane, in a plane or on a line.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Planarity {
    NonPlanar,
    /// In a plane with this normal (as the plane made from it gives it back).
    Planar(V3),
    /// On a line; the normal of the plane written for it.
    Linear(V3),
}

/// The point and normal the reference planarity test gives for `points`, with its verdict.
fn planarity_raw(points: &[V3]) -> (u8, V3, V3) {
    match points.len() {
        0 => return (0, [0.0; 3], [0.0; 3]),
        1 => return (2, points[0], Z_AXIS),
        2 => {
            if points_equal(points[0], points[1]) {
                return (2, points[0], Z_AXIS);
            }
            let d = sub(points[1], points[0]);
            let normal = if perpendicular_to(d, Z_AXIS) {
                Z_AXIS
            } else {
                perpendicular(d)
            };
            return (2, points[0], normal);
        }
        _ => {}
    }
    if let Some((on, d)) = line_through(points, POINT_TOLERANCE) {
        let d = normalize(d);
        let normal = if perpendicular_to(d, Z_AXIS) {
            Z_AXIS
        } else {
            perpendicular(d)
        };
        return (2, on, normal);
    }
    match plane_through(points, POINT_TOLERANCE) {
        Some(plane) => (1, plane.origin, plane.normal()),
        None => (0, [0.0; 3], [0.0; 3]),
    }
}

/// How `points` lie, with the normal of the plane made from the test's point and normal.
pub(crate) fn planarity(points: &[V3]) -> Planarity {
    let (kind, at, normal) = planarity_raw(points);
    let written = || Plane::new(at, normal).normal();
    match kind {
        1 => Planarity::Planar(written()),
        2 => Planarity::Linear(written()),
        _ => Planarity::NonPlanar,
    }
}

/// Parameterizations of fit points.
pub(crate) const CHORD: i32 = 0;
pub(crate) const SQRT_CHORD: i32 = 1;
pub(crate) const UNIFORM: i32 = 2;
pub(crate) const CUSTOM: i32 = 15;
/// What a parameterization stays when it cannot be worked out.
const UNSET: i32 = 16;

fn distance(a: V3, b: V3) -> f64 {
    let dz = a[2] - b[2];
    let dy = a[1] - b[1];
    let dx = a[0] - b[0];
    (dy * dy + dx * dx + dz * dz).sqrt()
}

/// The parameterization fit `points` and their `knots` agree with, `hint` tried first.
pub(crate) fn parameterization(points: &[V3], knots: &[f64], hint: i32) -> i32 {
    let n = points.len();
    if n != knots.len() || n < 2 {
        return UNSET;
    }
    // Within 1e-10; a NaN difference passes, as the reference comparison lets it.
    #[allow(clippy::neg_cmp_op_on_partial_ord)]
    let close = |x: f64| !(x.abs() > 1e-10);
    let span = knots[1] - knots[0];
    if n == 2 {
        let d = distance(points[1], points[0]);
        let early = match hint {
            UNIFORM => (span == 1.0).then_some(UNIFORM),
            SQRT_CHORD => (1e-10 > (d.sqrt() - span).abs()).then_some(SQRT_CHORD),
            CHORD => (1e-10 > (d - span).abs()).then_some(CHORD),
            _ => None,
        };
        if let Some(k) = early {
            return k;
        }
        if 1e-10 > (d - span).abs() {
            return CHORD;
        }
        if 1e-10 > (d.sqrt() - span).abs() {
            return SQRT_CHORD;
        }
        return if span == 1.0 { UNIFORM } else { CUSTOM };
    }
    let uniform = || knots.iter().enumerate().all(|(i, &k)| close(k - i as f64));
    let d01 = distance(points[0], points[1]);
    let sqrt_chord = || {
        let r = d01.sqrt();
        (2..n).all(|i| {
            let di = distance(points[i - 1], points[i]);
            close((knots[i] - knots[i - 1]) * r - di.sqrt() * span)
        })
    };
    let chord = || {
        (2..n).all(|i| {
            let di = distance(points[i - 1], points[i]);
            close((knots[i] - knots[i - 1]) * d01 - span * di)
        })
    };
    match hint {
        UNIFORM if uniform() => return UNIFORM,
        SQRT_CHORD if sqrt_chord() => return SQRT_CHORD,
        CHORD if chord() => return CHORD,
        CUSTOM => return CUSTOM,
        _ => {}
    }
    if uniform() {
        UNIFORM
    } else if sqrt_chord() {
        SQRT_CHORD
    } else if chord() {
        CHORD
    } else {
        CUSTOM
    }
}

/// The distinct knots: the first, then each that differs from the one before by more than
/// the tolerance.
pub(crate) fn distinct_knots(knots: &[f64], tolerance: f64) -> Vec<f64> {
    let mut out = Vec::with_capacity(knots.len());
    if let Some(&first) = knots.first() {
        out.push(first);
    }
    for w in knots.windows(2) {
        if tolerance < (w[1] - w[0]).abs() {
            out.push(w[1]);
        }
    }
    out
}

/// Fit data as the spline object gives it back.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct FitData {
    pub points: Vec<V3>,
    /// The end tangents (zero when not given).
    pub start_tangent: V3,
    pub end_tangent: V3,
    /// Its point tolerance.
    pub tolerance: f64,
    /// Its parameterization: chord, square-root chord, uniform or custom.
    pub parameterization: i32,
}

/// The fit data built from a curve given by control points, asked to be parameterized as
/// `hint`, evaluated with `ev` (the curve's own evaluator, in the state earlier evaluations
/// left it); none unless the curve is a cubic.
pub(crate) fn build_fit_data(curve: &Curve, ev: &mut Evaluator<'_>, hint: i32) -> Option<FitData> {
    if curve.degree != 3 {
        return None;
    }
    let knots = distinct_knots(&curve.knots, curve.knot_tolerance);
    let points: Vec<V3> = knots.iter().map(|&u| ev.point(u)).collect();
    let parameterization = parameterization(&points, &knots, hint);
    // The tangents at the first and last distinct knots, which lie outside the domain
    // when the knot vector is not clamped.
    let (start_tangent, end_tangent) = match (curve.periodic, knots.first(), knots.last()) {
        (false, Some(&a), Some(&b)) => (ev.derivative(a), ev.derivative(b)),
        _ => ([0.0; 3], [0.0; 3]),
    };
    // A tangent within the vector tolerance of zero is kept as no tangent at all.
    let given = |t: V3| {
        if vectors_equal(t, [0.0; 3]) {
            [0.0; 3]
        } else {
            t
        }
    };
    let (start_tangent, end_tangent) = (given(start_tangent), given(end_tangent));
    Some(FitData {
        points,
        start_tangent,
        end_tangent,
        tolerance: POINT_TOLERANCE,
        parameterization,
    })
}

/// Whether the curve has a knot repeated at least `from` times and at most its degree.
pub(crate) fn has_repeated_knot(knots: &[f64], tolerance: f64, degree: usize, from: usize) -> bool {
    if knots.is_empty() {
        return false;
    }
    let mut run = 1usize;
    let mut runs = Vec::new();
    for w in knots.windows(2) {
        if tolerance < (w[1] - w[0]).abs() {
            runs.push(run);
            run = 1;
        } else {
            run += 1;
        }
    }
    runs.push(run);
    runs.iter().any(|&m| from <= m && m <= degree)
}

/// The groups of a DXF `SPLINE` the reader takes, gathered as it gathers them: each list in
/// file order, the last of a single group winning.
#[derive(Clone, Debug, Default)]
pub(crate) struct SplineGroups {
    /// Group 71 (zero when there is none).
    pub degree: i64,
    /// Group 70.
    pub flags: i64,
    /// Groups 40.
    pub knots: Vec<f64>,
    /// Groups 41.
    pub weights: Vec<f64>,
    /// Group 42 as the reader keeps it: the value when it is at least the global knot
    /// tolerance, else that tolerance; zero when there is none.
    pub knot_tolerance: f64,
    /// Group 44 (zero when there is none).
    pub fit_tolerance: f64,
    /// Groups 10.
    pub control_points: Vec<V3>,
    /// Groups 11.
    pub fit_points: Vec<V3>,
    /// Group 12 (zero when there is none).
    pub start_tangent: V3,
    /// Group 13 (zero when there is none).
    pub end_tangent: V3,
}

impl SplineGroups {
    /// Takes a group 42 value as the reader does.
    pub(crate) fn set_knot_tolerance(&mut self, value: f64) {
        self.knot_tolerance = if GLOBAL_KNOT_TOLERANCE <= value {
            value
        } else {
            GLOBAL_KNOT_TOLERANCE
        };
    }
}

/// A spline as the reader leaves it: its curve and the fit data the curve keeps.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct ReadSpline {
    pub curve: Curve,
    pub fit: Option<FitData>,
    /// The control hull shown: set only by a DWG record given by control points.
    pub hull: bool,
}

/// A tangent within the vector tolerance of zero is kept as none.
pub(crate) fn kept_tangent(t: V3) -> V3 {
    if vectors_equal(t, [0.0; 3]) {
        [0.0; 3]
    } else {
        t
    }
}

/// The spline the reader makes of a `SPLINE`'s groups, or `None` where it refuses them.
///
/// Fit points win: two or more, not just two equal ones, give the cubic through them, its
/// fit data those points (as the curve keeps them), the tangents given and the fit
/// tolerance, chord parameterized. Otherwise the spline needs control points and knots,
/// and, when rational (flag 4), one weight per control point; its knots are repaired and
/// it is built from them (flags 1 and 2 asking for a closed and a periodic curve). With
/// flags 2 and 2048 a closed curve not yet periodic is made periodic. With flag 1024 a
/// cubic is given fit data from its own points, parameterized as flags 64 (square-root
/// chord), 128 (uniform) or 256 (as flags 4096, 8192 and 16384 say: chord, square-root
/// chord, uniform; custom when none does or the curve is periodic) ask, else by chord.
/// These steps share one evaluator of the curve, as the reader's curve keeps its own.
pub(crate) fn read_spline(g: &SplineGroups) -> Option<ReadSpline> {
    if g.degree < 1 {
        return None;
    }
    if !g.fit_points.is_empty() {
        let pts = &g.fit_points;
        if pts.len() < 2 || (pts.len() == 2 && points_equal(pts[0], pts[1])) {
            return None;
        }
        let (knots, poles) =
            dxf_fit::spline_through(pts, g.start_tangent, g.end_tangent, g.fit_tolerance, CHORD)?;
        let curve = Curve {
            degree: 3,
            knots,
            knot_tolerance: GLOBAL_KNOT_TOLERANCE,
            stored: poles,
            weights: Vec::new(),
            rational: false,
            periodic: false,
        };
        let fit = FitData {
            points: dxf_fit::kept_points(pts, g.fit_tolerance),
            start_tangent: kept_tangent(g.start_tangent),
            end_tangent: kept_tangent(g.end_tangent),
            tolerance: dxf_fit::kept_tolerance(g.fit_tolerance),
            parameterization: CHORD,
        };
        return Some(ReadSpline {
            curve,
            fit: Some(fit),
            hull: false,
        });
    }
    if g.control_points.is_empty() || g.knots.is_empty() {
        return None;
    }
    let flags = g.flags;
    let rational = flags & 4 != 0;
    if rational && g.weights.len() != g.control_points.len() {
        return None;
    }
    let degree = usize::try_from(g.degree).ok()?;
    let mut knots = g.knots.clone();
    if !repair_knots(degree, &mut knots, g.knot_tolerance) {
        return None;
    }
    let mut curve = build(
        degree,
        rational,
        flags & 1 != 0,
        flags & 2 != 0,
        &g.control_points,
        &knots,
        g.knot_tolerance,
        &g.weights,
    )?;
    let mut cache: Option<EvalCache> = None;
    if flags & 0x802 == 0x802 {
        let mut ev = Evaluator::new(&curve);
        let (a, b) = ev.ends();
        if points_equal(a, b) && !curve.periodic {
            make_periodic(&mut curve);
        } else {
            cache = Some(ev.into_cache());
        }
    }
    let mut fit = None;
    if flags & 0x400 != 0 {
        let hint = if flags & 0x40 != 0 {
            SQRT_CHORD
        } else if flags & 0x80 != 0 {
            UNIFORM
        } else if flags & 0x100 != 0 {
            if curve.periodic {
                CUSTOM
            } else if flags & 0x1000 != 0 {
                CHORD
            } else if flags & 0x2000 != 0 {
                SQRT_CHORD
            } else if flags & 0x4000 != 0 {
                UNIFORM
            } else {
                CUSTOM
            }
        } else {
            CHORD
        };
        let mut ev = match cache {
            Some(c) => Evaluator::resume(&curve, c),
            None => Evaluator::new(&curve),
        };
        fit = build_fit_data(&curve, &mut ev, hint);
    }
    Some(ReadSpline {
        curve,
        fit,
        hull: false,
    })
}

/// Whether the curve is closed (its ends within the point tolerance) and, when it is and
/// is not periodic, whether its first derivatives at the ends of its domain agree within
/// the vector tolerance; evaluated in that order with one evaluator.
pub(crate) fn closure(curve: &Curve) -> (bool, bool) {
    let mut ev = Evaluator::new(curve);
    let (a, b) = ev.ends();
    let closed = points_equal(a, b);
    let mut smooth = false;
    if closed && !curve.periodic {
        let (u0, u1) = (ev.start_param(), ev.end_param());
        let d0 = ev.derivative(u0);
        let d1 = ev.derivative(u1);
        smooth = vectors_equal(d0, d1);
    }
    (closed, smooth)
}

/// Whether a curve is closed as the DWG writer finds it, and, when it is and is not
/// periodic, whether its first derivatives at its ends agree: both ends from the power
/// form, then the two derivatives, compared within the point and vector tolerances, in that
/// order with one evaluator.
pub(crate) fn written_closure(curve: &Curve) -> (bool, bool) {
    let mut ev = Evaluator::new(curve);
    let (u0, u1) = (ev.start_param(), ev.end_param());
    let a = ev.position(u0);
    let b = ev.position(u1);
    let closed = points_equal(a, b);
    let mut smooth = false;
    if closed && !curve.periodic {
        let d0 = ev.derivative(u0);
        let d1 = ev.derivative(u1);
        smooth = vectors_equal(d0, d1);
    }
    (closed, smooth)
}

/// What the writer puts in a `SPLINE` after its subclass marker.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct SplineOut {
    /// Group 210, written before the flags when the control points lie in a plane or on a
    /// line.
    pub normal: Option<V3>,
    /// Group 70.
    pub flags: i32,
    /// Group 71.
    pub degree: usize,
    /// Groups 40 (their count is group 72).
    pub knots: Vec<f64>,
    /// Groups 10 (their count is group 73).
    pub control_points: Vec<V3>,
    /// Groups 41, one after each control point (none when not rational).
    pub weights: Vec<f64>,
    /// Group 42.
    pub knot_tolerance: f64,
    /// Group 43.
    pub control_point_tolerance: f64,
    /// The fit data written (group 74, the fit point count, is zero without it).
    pub fit: Option<FitOut>,
}

/// The fit data a `SPLINE` is written with.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct FitOut {
    /// Group 44.
    pub tolerance: f64,
    /// Group 12, when the start tangent is not within the vector tolerance of zero.
    pub start_tangent: Option<V3>,
    /// Group 13, likewise.
    pub end_tangent: Option<V3>,
    /// Groups 11.
    pub points: Vec<V3>,
}

/// What the writer makes of a spline's curve and the fit data it keeps.
///
/// A periodic curve is written in its clamped form. The flags are: 1 closed (the ends of
/// the curve within the point tolerance), 2 periodic (or closed with equal end
/// derivatives), 4 rational, 8 planar, 16 linear, 512 control hull shown (`hull`), 1024
/// fit points kept, 2048 periodic, and
/// for fit points the parameterization: chord 32, square-root chord 64, uniform 128 when
/// no knot repeats more than once and at most the degree times; with such a knot chord
/// 4096, square-root chord 8192, uniform 16384, each with 256; any other parameterization
/// 256 alone. The fit data itself is written only for chord parameterized fit points of a
/// curve that is not periodic and has no such knot.
pub(crate) fn spline_out(curve: &Curve, fit: Option<&FitData>, hull: bool) -> SplineOut {
    let periodic = curve.periodic;
    let data = if periodic {
        make_non_periodic(curve)
    } else {
        curve.clone()
    };
    let (closed, smooth) = closure(curve);
    let points: Vec<V3> = (0..curve.stored.len())
        .map(|i| curve.control_point(i))
        .collect();
    let (planar, linear, normal) = match planarity(&points) {
        Planarity::NonPlanar => (false, false, None),
        Planarity::Planar(n) => (true, false, Some(n)),
        Planarity::Linear(n) => (true, true, Some(n)),
    };
    let kinked = has_repeated_knot(&curve.knots, curve.knot_tolerance, curve.degree, 2);
    let fit_count = fit.map_or(0, |f| f.points.len());
    let mut bits = 0;
    let mut write_fit = false;
    if fit_count > 0 {
        bits |= 1024;
        let kp = fit.map_or(UNSET, |f| f.parameterization);
        bits |= match (kp, kinked) {
            (CHORD, false) => 32,
            (CHORD, true) => 4096 | 256,
            (SQRT_CHORD, false) => 64,
            (SQRT_CHORD, true) => 8192 | 256,
            (UNIFORM, false) => 128,
            (UNIFORM, true) => 16384 | 256,
            _ => 256,
        };
        write_fit = kp == CHORD && !kinked && !periodic;
    }
    let flags = i32::from(closed)
        | i32::from(periodic || smooth) << 1
        | i32::from(curve.rational()) << 2
        | i32::from(planar) << 3
        | i32::from(linear) << 4
        | i32::from(hull) << 9
        | i32::from(periodic) << 11
        | bits;
    SplineOut {
        normal,
        flags,
        degree: data.degree,
        knots: data.knots.clone(),
        control_points: (0..data.stored.len())
            .map(|i| data.control_point(i))
            .collect(),
        weights: data.weights.clone(),
        knot_tolerance: data.knot_tolerance,
        control_point_tolerance: POINT_TOLERANCE,
        fit: fit.filter(|_| write_fit).map(|f| {
            let given = |t: V3| (!vectors_equal(t, [0.0; 3])).then_some(t);
            FitOut {
                tolerance: f.tolerance,
                start_tangent: given(f.start_tangent),
                end_tangent: given(f.end_tangent),
                points: f.points.clone(),
            }
        }),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Splines the reference reader built, or refused, from control points, recorded by
    /// calling its own routines: each `I` line the groups (degree, flags, knot tolerance,
    /// knots, control points, weights), each `O` line what it made of them.
    const VECTORS: &str = include_str!("dxf_spline_vectors.txt");

    fn bits(t: &str) -> f64 {
        f64::from_bits(u64::from_str_radix(t, 16).expect("hex"))
    }

    fn hex(x: f64) -> String {
        format!("{:016x}", x.to_bits())
    }

    /// The tokens after `label` in `line`, up to the next label.
    fn field<'a>(line: &'a str, label: &str) -> Option<Vec<&'a str>> {
        let mut it = line.split(' ');
        it.by_ref().find(|t| *t == label)?;
        Some(
            it.take_while(|t| t.len() == 16 || t.len() <= 2 && t.parse::<u8>().is_ok())
                .collect(),
        )
    }

    fn groups(line: &str) -> SplineGroups {
        let t: Vec<&str> = line.split_whitespace().collect();
        let mut q = 1;
        let mut next = || {
            let v = t[q];
            q += 1;
            v
        };
        let degree = next().parse().unwrap();
        let flags = next().parse().unwrap();
        let knot_tolerance = bits(next());
        let mut list = |label: &str, width: usize| {
            assert_eq!(next(), label);
            let n: usize = next().parse().unwrap();
            (0..n * width).map(|_| bits(next())).collect::<Vec<f64>>()
        };
        let knots = list("K", 1);
        let points = list("P", 3);
        let weights = list("W", 1);
        SplineGroups {
            degree,
            flags,
            knots,
            weights,
            knot_tolerance,
            control_points: points.chunks(3).map(|c| [c[0], c[1], c[2]]).collect(),
            ..SplineGroups::default()
        }
    }

    fn hexes(values: impl IntoIterator<Item = f64>) -> Vec<String> {
        values.into_iter().map(hex).collect()
    }

    #[test]
    fn matches_recorded_reads_and_writes() {
        let lines: Vec<&str> = VECTORS.lines().collect();
        assert_eq!(lines.len() % 2, 0);
        let mut built = 0;
        for (n, pair) in lines.chunks(2).enumerate() {
            let g = groups(pair[0]);
            let want = pair[1];
            let weights_given = g.flags & 4 == 0 || g.weights.len() == g.control_points.len();
            let reader_built = want.contains(" OK") && weights_given;
            let read = read_spline(&g);
            assert_eq!(read.is_some(), reader_built, "built or refused, case {n}");
            let Some(read) = read else { continue };
            built += 1;
            let curve = &read.curve;
            let per = field(want, "per").unwrap();
            assert_eq!(per[0] == "1", curve.periodic, "periodic, case {n}");
            if curve.periodic {
                let ev = Evaluator::new(curve);
                assert_eq!(
                    hex(ev.end_param() - ev.start_param()),
                    per[1],
                    "period, case {n}"
                );
            }
            let out = spline_out(curve, read.fit.as_ref(), false);
            let dd = field(want, "DD").unwrap();
            assert_eq!(out.degree.to_string(), dd[0], "degree, case {n}");
            assert_eq!(out.weights.is_empty(), dd[1] == "0", "rational, case {n}");
            assert_eq!(
                hex(out.knot_tolerance),
                field(want, "kt").unwrap()[0],
                "case {n}"
            );
            let k = field(want, "K").unwrap();
            assert_eq!(hexes(out.knots.iter().copied()), k[1..], "knots, case {n}");
            let p = field(want, "P").unwrap();
            let points = out.control_points.iter().flat_map(|p| p.iter().copied());
            assert_eq!(hexes(points), p[1..], "control points, case {n}");
            let w = want
                .split(" kt ")
                .nth(1)
                .and_then(|s| field(s, "W"))
                .unwrap();
            assert_eq!(
                hexes(out.weights.iter().copied()),
                w[1..],
                "weights, case {n}"
            );
            let closed = field(want, "cl").unwrap()[0] == "1";
            let smooth = field(want, "de").is_some_and(|d| d[0] == "1");
            assert_eq!(out.flags & 1 != 0, closed, "closed, case {n}");
            assert_eq!(
                out.flags & 2 != 0,
                curve.periodic || smooth,
                "flag 2, case {n}"
            );
            let pl = field(want, "PL").unwrap();
            let normal = out.normal.map(hexes);
            match pl[0] {
                "0" => assert_eq!(normal, None, "planarity, case {n}"),
                kind => {
                    assert_eq!(normal.unwrap_or_default(), pl[1..], "normal, case {n}");
                    assert_eq!(out.flags & 16 != 0, kind == "2", "linear, case {n}");
                }
            }
            assert_eq!(out.flags & 8 != 0, pl[0] != "0", "planar, case {n}");
            let fd = field(want, "FD").unwrap();
            match (&read.fit, fd[0]) {
                (None, "0") => {}
                (Some(f), "1") => {
                    let rest = want.split(" FD 1 ").nth(1).unwrap();
                    assert_eq!(
                        f.parameterization.to_string(),
                        field(rest, "kp").unwrap()[0]
                    );
                    assert_eq!(hex(f.tolerance), field(rest, "tol").unwrap()[0], "case {n}");
                    assert_eq!(
                        hexes(f.start_tangent),
                        field(rest, "t0").unwrap(),
                        "case {n}"
                    );
                    assert_eq!(hexes(f.end_tangent), field(rest, "t1").unwrap(), "case {n}");
                    let fp = field(rest, "F").unwrap();
                    let pts = f.points.iter().flat_map(|p| p.iter().copied());
                    assert_eq!(hexes(pts), fp[1..], "fit points, case {n}");
                }
                (fit, _) => panic!("fit data {fit:?} against {fd:?}, case {n}"),
            }
        }
        assert!(built > 300, "{built} built");
    }

    /// A periodic quadratic of one control point, written as the reader recorded it: the
    /// point repeated three times over the clamped domain.
    #[test]
    fn writes_a_periodic_curve_of_one_control_point() {
        let a = bits("4001c552cd2db388");
        let b = bits("400463d8c5b82dd9");
        let point = [bits("400b4fdf3b645a1d"), bits("bff9ced916872b02"), 0.0];
        let g = SplineGroups {
            degree: 2,
            flags: 2058,
            knots: vec![a, b],
            knot_tolerance: bits("3ddb7cdfd9d7bdbb"),
            control_points: vec![point],
            ..SplineGroups::default()
        };
        let read = read_spline(&g).expect("the reader builds it");
        assert!(read.curve.periodic);
        let out = spline_out(&read.curve, None, false);
        assert_eq!(out.knots, [a, a, a, b, b, b]);
        assert_eq!(out.control_points, [point; 3]);
    }

    /// Splines the reference library built through fit points, recorded by calling it:
    /// each `I` line the points, start and end tangents and fit tolerance, each `O` line
    /// the curve and the fit data it kept.
    const FIT_VECTORS: &str = include_str!("dxf_spline_fit_vectors.txt");

    #[test]
    fn matches_recorded_fit_point_reads() {
        let lines: Vec<&str> = FIT_VECTORS.lines().collect();
        let mut built = 0;
        for (n, pair) in lines.chunks(2).enumerate() {
            let t: Vec<&str> = pair[0].split_whitespace().collect();
            let count: usize = t[1].parse().unwrap();
            let v = |i: usize| [bits(t[i]), bits(t[i + 1]), bits(t[i + 2])];
            let points: Vec<V3> = (0..count).map(|i| v(2 + 3 * i)).collect();
            let at = 2 + 3 * count;
            assert_eq!((t[at], t[at + 4], t[at + 8]), ("S", "E", "T"));
            let g = SplineGroups {
                degree: 3,
                fit_points: points.clone(),
                start_tangent: v(at + 1),
                end_tangent: v(at + 5),
                fit_tolerance: bits(t[at + 9]),
                ..SplineGroups::default()
            };
            let read = read_spline(&g);
            // The library builds through two points the reader takes for one; the reader
            // refuses them first.
            if count == 2 && points_equal(points[0], points[1]) {
                assert!(read.is_none(), "case {n}");
                continue;
            }
            let read = read.unwrap_or_else(|| panic!("case {n} refused"));
            built += 1;
            let want = pair[1];
            let k = field(want, "K").unwrap();
            assert_eq!(
                hexes(read.curve.knots.iter().copied()),
                k[1..],
                "knots, case {n}"
            );
            let p = field(want, "P").unwrap();
            let poles = read.curve.stored.iter().flat_map(|p| p.iter().copied());
            assert_eq!(hexes(poles), p[1..], "control points, case {n}");
            let f = read.fit.expect("fit data");
            let rest = want.split(" FD 1 ").nth(1).unwrap();
            assert_eq!(
                f.parameterization.to_string(),
                field(rest, "kp").unwrap()[0]
            );
            assert_eq!(hex(f.tolerance), field(rest, "tol").unwrap()[0], "case {n}");
            assert_eq!(
                hexes(f.start_tangent),
                field(rest, "t0").unwrap(),
                "case {n}"
            );
            assert_eq!(hexes(f.end_tangent), field(rest, "t1").unwrap(), "case {n}");
            let fp = field(rest, "F").unwrap();
            let kept = f.points.iter().flat_map(|p| p.iter().copied());
            assert_eq!(hexes(kept), fp[1..], "fit points, case {n}");
        }
        assert!(built > 100, "{built} built");
    }

    /// Curves the reference DWG writer was given, recorded with its own routines: each
    /// line a curve as read (`d` degree, `p` periodic, `r` rational, `t` knot tolerance, `K`
    /// knots, `P` stored points, `W` weights), then `E` its start and end parameters and the
    /// points there, `C` whether it is closed, and `L` the closed and periodic flags of the
    /// curve written before release 2013 and, when it is closed and not periodic, whether its
    /// end derivatives agree (`-` when not tested).
    const CLOSURE_VECTORS: &str = include_str!("dwg_closure_vectors.txt");

    #[test]
    fn the_dwg_writer_finds_closure_as_the_reference_does() {
        let mut n = 0;
        for line in CLOSURE_VECTORS.lines() {
            let t: Vec<&str> = line.split(' ').collect();
            let at = |label: &str| t.iter().position(|x| *x == label).expect(label) + 1;
            let count = |label: &str| t[at(label)].parse::<usize>().expect("count");
            let reals = |label: &str| -> Vec<f64> {
                let i = at(label) + 1;
                t[i..i + count(label)].iter().map(|x| bits(x)).collect()
            };
            let stored: Vec<f64> = {
                let i = at("P") + 1;
                t[i..i + 3 * count("P")].iter().map(|x| bits(x)).collect()
            };
            let curve = Curve {
                degree: t[at("d")].parse().expect("degree"),
                knots: reals("K"),
                knot_tolerance: bits(t[at("t")]),
                stored: stored.chunks(3).map(|c| [c[0], c[1], c[2]]).collect(),
                weights: reals("W"),
                rational: t[at("r")] == "1",
                periodic: t[at("p")] == "1",
            };
            let e = at("E");
            let mut ev = Evaluator::new(&curve);
            let (u0, u1) = (ev.start_param(), ev.end_param());
            let a = ev.position(u0);
            let b = ev.position(u1);
            let got: Vec<String> = [u0, u1].into_iter().chain(a).chain(b).map(hex).collect();
            assert_eq!(got, t[e..e + 8], "{}: ends", t[0]);
            assert_eq!(
                written_closure(&curve).0,
                t[at("C")] == "1",
                "{}: closed",
                t[0]
            );
            let written = if curve.periodic {
                make_non_periodic(&curve)
            } else {
                curve.clone()
            };
            let l = at("L");
            let (closed, smooth) = written_closure(&written);
            assert_eq!(closed, t[l] == "1", "{}: closed when written", t[0]);
            assert_eq!(written.periodic, t[l + 1] == "1", "{}: periodic", t[0]);
            if t[l + 2] != "-" {
                assert_eq!(smooth, t[l + 2] == "1", "{}: end derivatives", t[0]);
            }
            n += 1;
        }
        assert_eq!(n, 556);
    }
}

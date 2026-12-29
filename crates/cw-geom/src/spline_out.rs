//! What the reference database's spline object derives from its curve when it is written:
//! the plane its control points lie in, whether it is closed, and the groups of a DXF
//! `SPLINE` (see the translators' DXF spline module for the reader side and the fit data
//! built from control points).
//!
//! **Planarity.** One control point, or two equal ones, lie on a line with the Z axis as
//! normal. Two others lie on their line, whose normal is the Z axis when the line is
//! perpendicular to it and otherwise a unit vector perpendicular to the line. Three or more
//! lie on a line when every point is within the point tolerance (1e-10) of the line through
//! the two points farthest apart along one axis; else in a plane when every point is within
//! it of the plane through those two points and the point farthest from their line (normal
//! flipped away from minus X, Y and Z); else in no plane. The normal written is that of the
//! plane made from the result, which normalizes it again.

use crate::span_eval::{Curve, Evaluator};
use crate::spline_data::{POINT_TOLERANCE, make_non_periodic};

/// A point or vector.
pub type V3 = [f64; 3];

/// The vector tolerance of the comparisons.
pub const VECTOR_TOLERANCE: f64 = 1e-12;

/// The Z axis.
pub const Z_AXIS: V3 = [0.0, 0.0, 1.0];

/// The length, its squares summed y, x, z.
pub fn length(v: V3) -> f64 {
    (v[1] * v[1] + v[0] * v[0] + v[2] * v[2]).sqrt()
}

/// `v` scaled to unit length when it is longer than the vector tolerance.
pub fn normalize(v: V3) -> V3 {
    let l = length(v);
    if VECTOR_TOLERANCE < l {
        let r = 1.0 / l;
        [r * v[0], r * v[1], r * v[2]]
    } else {
        v
    }
}

/// Whether `a` and `b` lie within `tolerance` of each other.
pub fn within(a: V3, b: V3, tolerance: f64) -> bool {
    let dx = a[0] - b[0];
    let dy = a[1] - b[1];
    let dz = a[2] - b[2];
    dy * dy + dx * dx + dz * dz <= tolerance * tolerance
}

/// Equal within the vector tolerance.
pub fn vectors_equal(a: V3, b: V3) -> bool {
    within(a, b, VECTOR_TOLERANCE)
}

/// Equal within the point tolerance.
pub fn points_equal(a: V3, b: V3) -> bool {
    within(a, b, POINT_TOLERANCE)
}

/// `a - b`.
pub fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

/// `a × b`.
pub fn cross(a: V3, b: V3) -> V3 {
    [
        b[2] * a[1] - b[1] * a[2],
        b[0] * a[2] - a[0] * b[2],
        a[0] * b[1] - b[0] * a[1],
    ]
}

/// `-v`.
pub fn negated(v: V3) -> V3 {
    [-v[0], -v[1], -v[2]]
}

/// A vector perpendicular to `v`, before scaling.
pub fn ortho(v: V3) -> V3 {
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
pub fn perpendicular(v: V3) -> V3 {
    normalize(ortho(v))
}

/// Of unit length within the vector tolerance.
pub fn unit_length(v: V3) -> bool {
    let l = length(v);
    0.5 < l && vectors_equal(v, [v[0] / l, v[1] / l, v[2] / l])
}

/// Perpendicular within the vector tolerance.
pub fn perpendicular_to(a: V3, b: V3) -> bool {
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
pub fn minus_axis(v: V3, axes: &[V3]) -> bool {
    axes.iter().any(|&a| vectors_equal(v, negated(a)))
}

/// The X axis.
pub const X_AXIS: V3 = [1.0, 0.0, 0.0];
/// The Y axis.
pub const Y_AXIS: V3 = [0.0, 1.0, 0.0];

/// The two points farthest apart along one axis (the axis of the widest spread, the first
/// on a tie), when that spread is at least `tolerance`.
pub fn farthest(points: &[V3], tolerance: f64) -> Option<(usize, usize)> {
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
pub fn line_through(points: &[V3], tolerance: f64) -> Option<(V3, V3)> {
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
pub enum Planarity {
    /// In no plane.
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
pub fn planarity(points: &[V3]) -> Planarity {
    let (kind, at, normal) = planarity_raw(points);
    let written = || Plane::new(at, normal).normal();
    match kind {
        1 => Planarity::Planar(written()),
        2 => Planarity::Linear(written()),
        _ => Planarity::NonPlanar,
    }
}

/// Parameterizations of fit points.
pub const CHORD: i32 = 0;
/// Square-root chord.
pub const SQRT_CHORD: i32 = 1;
/// Uniform.
pub const UNIFORM: i32 = 2;
/// Custom.
pub const CUSTOM: i32 = 15;
/// What a parameterization stays when it cannot be worked out.
pub const UNSET: i32 = 16;

/// The distance, its squares summed y, x, z.
pub fn distance(a: V3, b: V3) -> f64 {
    let dz = a[2] - b[2];
    let dy = a[1] - b[1];
    let dx = a[0] - b[0];
    (dy * dy + dx * dx + dz * dz).sqrt()
}

/// Fit data as the spline object gives it back.
#[derive(Clone, Debug, PartialEq)]
pub struct FitData {
    /// The fit points.
    pub points: Vec<V3>,
    /// The start tangent (zero when not given).
    pub start_tangent: V3,
    /// The end tangent (zero when not given).
    pub end_tangent: V3,
    /// Its point tolerance.
    pub tolerance: f64,
    /// Its parameterization: chord, square-root chord, uniform or custom.
    pub parameterization: i32,
}

/// Whether the curve has a knot repeated at least `from` times and at most its degree.
pub fn has_repeated_knot(knots: &[f64], tolerance: f64, degree: usize, from: usize) -> bool {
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

/// Whether the curve is closed (its ends within the point tolerance) and, when it is and
/// is not periodic, whether its first derivatives at the ends of its domain agree within
/// the vector tolerance; evaluated in that order with one evaluator.
pub fn closure(curve: &Curve) -> (bool, bool) {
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
pub fn written_closure(curve: &Curve) -> (bool, bool) {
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
pub struct SplineOut {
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
pub struct FitOut {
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
pub fn spline_out(curve: &Curve, fit: Option<&FitData>, hull: bool) -> SplineOut {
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

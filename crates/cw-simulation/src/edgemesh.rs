//! Edge discretisation: the nodes the local mesher places along one B-Rep edge
//! before it meshes the faces the edge bounds.
//!
//! An edge of length `L` meshed at size `h` starts as `n = max(1, round(L/h))`
//! segments of equal parameter span (one more when an even count is asked for and
//! `n` is odd). A turn pass then splits, at its arc-length midpoint, every segment
//! whose chord is longer than `minFraction² · h` and that either turns too far
//! (the angles from the midpoint tangent to the two end tangents add up to within
//! 0.1° of the turn limit), sags too far from its chord (`deviation / chord` above
//! `0.6 · tan(turn/4)`), or, on a fillet edge, sags more than the fillet limit.
//! Below `minFraction · h` the turn limit and its sag ratio are those of twice the
//! turn angle. Passes repeat until none splits.
//!
//! The fillet limit applies only to edges whose every adjacent face is a torus:
//! it is the mean, over the segments, of the sag of a 90° arc on the face's
//! smaller principal radius, scaled down where the edge's own chord at that sag
//! is long against the face's (see [`fillet_deviation_limit`]).

use cw_math::Point3;
use cw_math::Vector3;
use cw_math::eval::{CurveEvaluator3, EvalError, SurfaceEvaluator};

/// The settings the edge discretisation reads.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EdgeMeshParams {
    /// Element size `h` on the edge (model length units).
    pub size: f64,
    /// Maximum turn angle, degrees.
    pub max_turn_deg: f64,
    /// Minimum element size as a fraction of `size`.
    pub min_size_fraction: f64,
    /// Whether the initial segment count is made even.
    pub even_segments: bool,
    /// The alternative split criteria the mesher retries with after a failed
    /// surface mesh (tighter turn and sag limits, chords at most `1.15 · h`).
    pub retry_criteria: bool,
}

/// Turn-pass budget: a guard of our own against a curve whose evaluation never
/// lets the pass settle; ordinary edges settle in a handful of passes.
const MAX_PASSES: usize = 64;

/// The degrees between two directions: 0 when their normalised dot product is at
/// least 1, 180 when at most −1 (or a direction is zero-length, 0).
fn angle_deg(a: Vector3, b: Vector3) -> f64 {
    let den = (a.dot(a) * b.dot(b)).sqrt();
    if den <= 0.0 {
        return 0.0;
    }
    let c = a.dot(b) / den;
    if c >= 1.0 {
        0.0
    } else if c <= -1.0 {
        180.0
    } else {
        c.acos().to_degrees()
    }
}

/// Point and unit tangent of `curve` at `t`.
fn point_tangent(curve: &dyn CurveEvaluator3, t: f64) -> Result<(Point3, Vector3), EvalError> {
    let d = curve.evaluate(t, 1)?;
    let len = d.d1.length();
    let tan = if len > 0.0 { d.d1 / len } else { d.d1 };
    Ok((d.point, tan))
}

/// The parameter at `fraction` of the arc length from `a` to `b`.
pub(crate) fn parameter_at_fraction(
    curve: &dyn CurveEvaluator3,
    a: f64,
    b: f64,
    fraction: f64,
) -> Result<f64, EvalError> {
    let len = cw_math::eval::numeric::arc_length(curve, a, b)?;
    if len == 0.0 {
        return Ok(a + (b - a) * fraction);
    }
    let t = cw_math::eval::numeric::parameter_at_length(curve, a, len * fraction)?;
    // Keep the result inside the span (a periodic curve may wrap).
    let (lo, hi) = if a <= b { (a, b) } else { (b, a) };
    Ok(t.clamp(lo, hi))
}

/// The arc length of `curve` over `[t0, t1]`, never negative.
pub(crate) fn edge_length(curve: &dyn CurveEvaluator3, t0: f64, t1: f64) -> Result<f64, EvalError> {
    Ok(cw_math::eval::numeric::arc_length(curve, t0, t1)?.abs())
}

/// Distance from `m` to the line through `a` along the unit `dir`.
fn off_line(a: Point3, dir: Vector3, m: Point3) -> f64 {
    let v = m - a;
    (v - dir * v.dot(dir)).length()
}

/// The node parameters of the edge `curve` over `[t0, t1]`, both ends included.
///
/// `segments` fixes the initial segment count (0: from the length and size).
/// `limit` receives the initial parameters and returns the fillet deviation
/// limit (a length; not positive means none).
///
/// # Errors
/// Curve evaluation failures.
pub fn discretise_edge(
    curve: &dyn CurveEvaluator3,
    t0: f64,
    t1: f64,
    p: &EdgeMeshParams,
    segments: usize,
    limit: impl FnOnce(&[f64]) -> Result<f64, EvalError>,
) -> Result<Vec<f64>, EvalError> {
    let h = p.size;
    if !h.is_finite() || h <= 0. || !t0.is_finite() || !t1.is_finite() || t0 == t1 {
        return Err(EvalError::InvalidTolerance);
    }
    let length = edge_length(curve, t0, t1)?;
    let mut n = if segments == 0 {
        // The truncated `L/h + 0.5`, at least one.
        let r = (length / h + 0.5).floor();
        if r > 1.0 { r as usize } else { 1 }
    } else {
        segments
    };
    if n > crate::tetmesh::MAX_LATTICE_NODES {
        return Err(EvalError::NoSolution);
    }
    if p.even_segments && n % 2 == 1 {
        n += 1;
    }
    let dt = (t1 - t0) / n as f64;
    // The walk: equal parameter steps until the next half step passes the end.
    let mut ts = Vec::with_capacity(n + 1);
    ts.push(t0);
    loop {
        let last = *ts.last().expect("walk starts with t0");
        let next = last + dt;
        if next == last || !next.is_finite() {
            return Err(EvalError::NoSolution);
        }
        ts.push(next);
        let probe = next + dt * 0.5;
        let more = if dt >= 0.0 { probe < t1 } else { t1 < probe };
        if !(more || probe == t1) {
            break;
        }
    }
    // Rescale so the last node lands on the end exactly.
    let last = *ts.last().expect("walk pushed a node");
    if (t1 - t0).abs() * 1e-10 < (last - t1).abs() {
        let scale = (t1 - t0) / (last - t0);
        let k = ts.len() - 1;
        for t in &mut ts[..k] {
            *t = (*t - t0) * scale + t0;
        }
    }
    *ts.last_mut().expect("walk pushed a node") = t1;

    // The turn pass.
    let turn = p.max_turn_deg;
    let min_frac = p.min_size_fraction;
    let sag = (turn * 0.25).to_radians().tan() * 0.5 * 1.2;
    let lim = {
        let l = limit(&ts)?;
        if l <= 0.0 { f64::MAX } else { l }
    };
    // The whole-edge flag the retry criteria read.
    let whole_edge_turns = {
        let (p0, a0) = point_tangent(curve, ts[0])?;
        let tm = parameter_at_fraction(curve, ts[0], t1, 0.5)?;
        let (pm, am) = point_tangent(curve, tm)?;
        let (pe, ae) = point_tangent(curve, t1)?;
        let polyline = (p0 - pm).length() + (pm - pe).length();
        let turned = angle_deg(am, ae) + angle_deg(a0, am);
        turned > 150.0
            || (turned > 120.0 && h < polyline)
            || (turned > 95.0 && h * 1.5 < polyline)
            || h + h < polyline
    };
    for _ in 0..MAX_PASSES {
        if ts.len() < 2 {
            break;
        }
        let mut split = false;
        let (mut p_prev, mut t_prev) = point_tangent(curve, ts[0])?;
        let mut i = 1;
        while i < ts.len() {
            let (p_i, t_i) = point_tangent(curve, ts[i])?;
            let tm = parameter_at_fraction(curve, ts[i - 1], ts[i], 0.5)?;
            let (p_m, t_m) = point_tangent(curve, tm)?;
            let a1 = angle_deg(t_m, t_prev);
            let a2 = angle_deg(t_m, t_i);
            let chord_v = p_i - p_prev;
            let chord = chord_v.length();
            let dir = if chord > 0.0 {
                chord_v / chord
            } else {
                chord_v
            };
            let dev = off_line(p_prev, dir, p_m);
            let mut do_split = false;
            if min_frac * min_frac * h < chord || lim < h {
                let (allow, s) = if chord < h * min_frac {
                    let a = turn + turn;
                    (a, (a * 0.25).to_radians().tan() * 0.5 * 1.2)
                } else {
                    (turn, sag)
                };
                do_split = if p.retry_criteria {
                    let calm = !whole_edge_turns
                        || ((a1 + a2) - allow * 0.6 < -0.1 && dev / chord <= s * 0.6 && dev <= lim);
                    !(calm && chord <= h * 1.15)
                } else {
                    -0.1 <= (a1 + a2) - allow || s < dev / chord || lim < dev
                };
            }
            if do_split {
                if ts.len() >= crate::tetmesh::MAX_LATTICE_NODES {
                    return Err(EvalError::NoSolution);
                }
                ts.insert(i, tm);
                split = true;
                i += 2;
            } else {
                i += 1;
            }
            p_prev = p_i;
            t_prev = t_i;
        }
        if !split {
            break;
        }
    }
    Ok(ts)
}

/// The principal radii of `surface` at `uv`: `1/|k|` for each principal
/// curvature `k`, `1e40` where `|k| < 1e-7`.
///
/// # Errors
/// Surface evaluation failures.
pub fn principal_radii(
    surface: &dyn SurfaceEvaluator,
    uv: cw_math::Point2,
) -> Result<(f64, f64), EvalError> {
    let d = surface.evaluate(uv, 2)?;
    let n = d.du.cross(d.dv);
    let nl = n.length();
    if nl <= 0.0 {
        return Ok((1e40, 1e40));
    }
    let n = n / nl;
    // First and second fundamental forms.
    let (e, f, g) = (d.du.dot(d.du), d.du.dot(d.dv), d.dv.dot(d.dv));
    let (l, m, nn) = (d.duu.dot(n), d.duv.dot(n), d.dvv.dot(n));
    let det = e * g - f * f;
    if det <= 0.0 {
        return Ok((1e40, 1e40));
    }
    let mean = (e * nn - 2.0 * f * m + g * l) / (2.0 * det);
    let gauss = (l * nn - m * m) / det;
    let disc = (mean * mean - gauss).max(0.0).sqrt();
    let radius = |k: f64| if k.abs() < 1e-7 { 1e40 } else { 1.0 / k.abs() };
    Ok((radius(mean + disc), radius(mean - disc)))
}

/// The fillet deviation limit of an edge over the node parameters `ts`, or −1
/// when some adjacent face is not a torus (or a face's radii are unavailable or
/// above 1e7).
///
/// Per segment: the edge radius `R = (chord/2) / sin((a1+a2)/2)` from the
/// midpoint tangent's angles to the end tangents; per torus face, the smaller
/// principal radius `ρ` at the midpoint, the sag `ρ(1 − 1/√2)` of a 90° arc on
/// it and that arc's chord `√2·ρ`; the edge chord at the same sag (`h` when `R`
/// is at least 1e15); when that chord exceeds 3.5 times the face chord the sag is
/// scaled by `3.5 · face chord / edge chord`. Two faces' sags are averaged. The
/// limit is the mean over the segments with a non-zero sag.
///
/// # Errors
/// Curve or surface evaluation failures.
pub fn fillet_deviation_limit(
    curve: &dyn CurveEvaluator3,
    h: f64,
    ts: &[f64],
    faces: &[&dyn SurfaceEvaluator],
    torus: &[bool],
) -> Result<f64, EvalError> {
    if faces.is_empty() || torus.iter().any(|t| !t) {
        return Ok(-1.0);
    }
    let mut count = 0.0;
    let mut sum = 0.0;
    for w in ts.windows(2) {
        let tm = parameter_at_fraction(curve, w[0], w[1], 0.5)?;
        let (pm, am) = point_tangent(curve, tm)?;
        let (pa, aa) = point_tangent(curve, w[0])?;
        let (pb, ab) = point_tangent(curve, w[1])?;
        let turned = (angle_deg(aa, am) + angle_deg(ab, am)) * 0.5;
        let chord = (pa - pb).length();
        let s = turned.to_radians().sin();
        let r_edge = if s <= 1e-15 {
            f64::MAX
        } else {
            chord * 0.5 / s
        };
        let mut seg = 0.0;
        for face in faces {
            let uv = face.parameter_at_point(pm)?;
            let (r1, r2) = principal_radii(*face, uv)?;
            let rho = r1.min(r2);
            if rho > 1e7 {
                return Ok(-1.0);
            }
            let half = rho * std::f64::consts::FRAC_PI_4.sin();
            let a = (rho * rho - (half + half) * (half + half) * 0.25)
                .max(0.0)
                .sqrt();
            let mut sag = rho - a;
            let face_chord = (rho * rho - a * a).max(0.0).sqrt() * 2.0;
            let edge_chord = if r_edge >= 1e15 {
                h
            } else {
                let x = r_edge - sag;
                (r_edge * r_edge - x * x).max(0.0).sqrt() * 2.0
            };
            let ratio = edge_chord / face_chord;
            if ratio > 3.5 {
                sag *= 3.5 * face_chord / edge_chord;
            }
            seg += sag;
        }
        if faces.len() == 2 {
            seg *= 0.5;
        }
        if seg != 0.0 {
            count += 1.0;
            sum += seg;
        }
    }
    Ok(sum / if count > 0.0 { count } else { 1.0 })
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_geom::{Arc3D, Curve3D, Line3D};
    use cw_math::eval::CurveEvaluator;

    fn params(size: f64) -> EdgeMeshParams {
        EdgeMeshParams {
            size,
            max_turn_deg: 60.0,
            min_size_fraction: 0.2,
            even_segments: false,
            retry_criteria: false,
        }
    }

    #[test]
    fn straight_edge_gets_equal_segments() {
        let line = Curve3D::Line(
            Line3D::create(Point3::new(0.0, 0.0, 0.0), Point3::new(10.0, 0.0, 0.0)).unwrap(),
        );
        let r = line.parameter_range();
        assert!(discretise_edge(&line, r.start, r.start, &params(1.), 0, |_| Ok(-1.)).is_err());
        assert!(discretise_edge(&line, r.start, r.end, &params(1e-30), 0, |_| Ok(-1.)).is_err());
        let ts = discretise_edge(&line, r.start, r.end, &params(1.0), 0, |_| Ok(-1.0)).unwrap();
        assert_eq!(ts.len(), 11);
        for (i, t) in ts.iter().enumerate() {
            let want = r.start + (r.end - r.start) * i as f64 / 10.0;
            assert!((t - want).abs() < 1e-12, "{t} vs {want}");
        }
        // 10.4 / 1 rounds down, 10.6 up.
        let ts =
            discretise_edge(&line, r.start, r.end, &params(10.0 / 10.4), 0, |_| Ok(-1.0)).unwrap();
        assert_eq!(ts.len(), 11);
        let ts =
            discretise_edge(&line, r.start, r.end, &params(10.0 / 10.6), 0, |_| Ok(-1.0)).unwrap();
        assert_eq!(ts.len(), 12);
        let mut even = params(10.0 / 7.0);
        even.even_segments = true;
        let ts = discretise_edge(&line, r.start, r.end, &even, 0, |_| Ok(-1.0)).unwrap();
        assert_eq!(ts.len(), 9);
    }

    fn half_circle(radius: f64) -> Curve3D {
        Curve3D::Arc(
            Arc3D::create_by_center(
                Point3::new(0.0, 0.0, 0.0),
                Vector3::new(0.0, 0.0, 1.0),
                Vector3::new(1.0, 0.0, 0.0),
                radius,
                0.0,
                std::f64::consts::PI,
            )
            .unwrap(),
        )
    }

    fn spans(ts: &[f64]) -> Vec<f64> {
        ts.windows(2).map(|w| w[1] - w[0]).collect()
    }

    #[test]
    fn arc_is_split_until_each_segment_turns_less_than_the_limit() {
        use std::f64::consts::PI;
        // Radius 1 at size 1: round(pi + 0.5) = 3 segments of 60 degrees. A segment
        // spanning a turns a/2 + a/2 = a from its midpoint to its ends, so 60 is
        // within 0.1 of the limit and splits; 30 stays (sag ratio tan(7.5)/2 = 0.066
        // under 0.6 tan(15) = 0.161). Six segments.
        let arc = half_circle(1.0);
        let r = arc.parameter_range();
        let ts = discretise_edge(&arc, r.start, r.end, &params(1.0), 0, |_| Ok(-1.0)).unwrap();
        assert_eq!(ts.len(), 7);
        for s in spans(&ts) {
            assert!((s - PI / 6.0).abs() < 1e-9, "{s}");
        }
        // At size 10 the edge starts as one segment. 180 splits; each 90-degree
        // half has a chord of 1.41, under minFraction * h = 2, so its limit is twice
        // the turn (120) with sag ratio 0.6 tan(30) = 0.35 against tan(22.5)/2 =
        // 0.21: two segments.
        let ts = discretise_edge(&arc, r.start, r.end, &params(10.0), 0, |_| Ok(-1.0)).unwrap();
        assert_eq!(ts.len(), 3);
        for s in spans(&ts) {
            assert!((s - PI / 2.0).abs() < 1e-9, "{s}");
        }
    }

    #[test]
    fn short_chords_are_left_alone() {
        // Radius 0.01: every chord is below minFrac^2 * h = 0.04, so no split.
        let arc = half_circle(0.01);
        let r = arc.parameter_range();
        let ts = discretise_edge(&arc, r.start, r.end, &params(1.0), 0, |_| Ok(-1.0)).unwrap();
        assert_eq!(ts.len(), 2);
    }

    #[test]
    fn torus_radii() {
        let t = cw_geom::Torus::create(
            Point3::new(0.0, 0.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            5.0,
            1.0,
        )
        .unwrap();
        let s = cw_geom::Surface::Torus(t);
        // Outer equator: radii 1 (minor) and R + r = 6.
        let uv = s.parameter_at_point(Point3::new(6.0, 0.0, 0.0)).unwrap();
        let (a, b) = principal_radii(&s, uv).unwrap();
        let (lo, hi) = (a.min(b), a.max(b));
        assert!((lo - 1.0).abs() < 1e-9, "{lo}");
        assert!((hi - 6.0).abs() < 1e-9, "{hi}");
    }

    #[test]
    fn fillet_limit_is_the_quarter_arc_sag_on_the_minor_radius() {
        use std::f64::consts::FRAC_PI_2;
        let torus = cw_geom::Surface::Torus(
            cw_geom::Torus::create(
                Point3::new(0.0, 0.0, 0.0),
                Vector3::new(0.0, 0.0, 1.0),
                5.0,
                1.0,
            )
            .unwrap(),
        );
        let edge = Curve3D::Arc(
            Arc3D::create_by_center(
                Point3::new(0.0, 0.0, 0.0),
                Vector3::new(0.0, 0.0, 1.0),
                Vector3::new(1.0, 0.0, 0.0),
                6.0,
                0.0,
                FRAC_PI_2,
            )
            .unwrap(),
        );
        let ts = [0.0, FRAC_PI_2 / 2.0, FRAC_PI_2];
        let lim = fillet_deviation_limit(&edge, 1.0, &ts, &[&torus], &[true]).unwrap();
        let want = 1.0 - std::f64::consts::FRAC_1_SQRT_2;
        assert!((lim - want).abs() < 1e-9, "{lim} vs {want}");
        // Any face that is not a torus switches the limit off.
        let none = fillet_deviation_limit(&edge, 1.0, &ts, &[&torus], &[false]).unwrap();
        assert_eq!(none, -1.0);
    }

    #[test]
    fn recorded_filleted_cube_edges() {
        // The reference meshed a 4 cm cube with 0.5 cm fillets on two
        // perpendicular edges at size 0.4 (4 x 0.1) through the general
        // mesher: its straight edges and fillet tangent lines got 10 equal
        // segments, each 90 degree fillet arc 2 segments of 45 degrees.
        let p = params(0.4);
        let line = Curve3D::Line(
            Line3D::create(Point3::new(0.0, 0.0, 3.5), Point3::new(4.0, 0.0, 3.5)).unwrap(),
        );
        let r = line.parameter_range();
        let ts = discretise_edge(&line, r.start, r.end, &p, 0, |_| Ok(-1.0)).unwrap();
        assert_eq!(ts.len(), 11);
        let arc = Curve3D::Arc(
            Arc3D::create_by_center(
                Point3::new(0.0, 0.5, 3.5),
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, -1.0, 0.0),
                0.5,
                0.0,
                std::f64::consts::FRAC_PI_2,
            )
            .unwrap(),
        );
        let r = arc.parameter_range();
        let ts = discretise_edge(&arc, r.start, r.end, &p, 0, |_| Ok(-1.0)).unwrap();
        assert_eq!(ts.len(), 3);
        let mid = (ts[0] + ts[2]) / 2.0;
        assert!((ts[1] - mid).abs() < 1e-12);
    }
}
